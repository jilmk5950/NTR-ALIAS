using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Geometry;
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
/// Non-blocking MouseCallback allowing direct 3D viewport dragging of Shape/FormFactor arrows,
/// Custom (VSR) corner angle protractors, 6 station scale arrows, individual CVs,
/// Modify Range grips, Modify Parameter contact-line sliders, and Crown handle.
/// </summary>
public sealed class BlendHandleMouseCallback : MouseCallback, IDisposable
{
    private const double HitRadiusPixels = 16.0;
    private const double CtrlFineMultiplier = 0.15;
    private const double RightClickMaxMovePxSq = 25.0; // 5px threshold to distinguish click from camera orbit
    private const long HoverHitTestIntervalMs = 16; // Cap idle hover hit-testing at ~60Hz for high-polling mice

    private readonly Stopwatch _hoverThrottle = Stopwatch.StartNew();

    private readonly RhinoDoc _doc;
    private readonly BlendDisplayConduit _conduit;
    private readonly Func<BlendDefinition> _getDefinition;
    private readonly Func<IReadOnlyCollection<Guid>> _getExcludedOsnapObjectIds;
    private readonly Action<BlendDefinition> _onDefinitionEdited;
    private readonly Action _onDragCompleted;
    private readonly Action _onConfirmRequested;
    private readonly Action _onRedrawRequested;
    private readonly Func<IReadOnlyDictionary<Guid, Brep>?>? _getParentBrepOverrides;
    private readonly Action<BlendHandleId>? _onDragStarted;
    private readonly CurveDragOsnapHelper _osnap = new();

    private BlendHandleId _draggingHandle = BlendHandleId.None;
    private bool _rightClickPending;
    private System.Drawing.Point _rightDownPoint;
    private bool _didEditDuringDrag;
    private bool _hasLastDragSample;
    private bool _wasRangeSnappedLastFrame;
    private double _lastRawScalar;
    private double _accumulatedScalar;

    private double _ffRefLengthAt1;
    private Point3d _crownDragOrigin;
    private Vector3d _crownDragAxis;
    private double _crownDragMidChord;

    // Range drag snapshots so transitioning a FlowControl-trimmed end to manual range has zero jump.
    private double _rangeDragOtherSideStart;
    private double _rangeDragOtherSideEnd;
    private double _rangeDragSameSideOpposite;

    // Custom (VSR) drag snapshots (eliminating any initial jump on mouse-down).
    private CustomAngleHandleAnchor _angleDragAnchor;

    private Point3d _stationDragOrigin;
    private Vector3d _stationDragAxis;
    private double _stationDragBaseLen1;

    private readonly record struct CvDragItem(
        int U,
        int V,
        Point3d BasePos,
        Point3d StartPos,
        Vector3d LocalAxis,
        Vector3d Cross,
        Vector3d Edge,
        Vector3d Normal,
        bool NormalLocked);

    private int _cvDragU = -1;
    private int _cvDragV = -1;
    private Point3d _cvDragStartPos;
    private Vector3d _cvDragAxis;
    private readonly List<CvDragItem> _cvDragItems = new();
    private ShortPathDragSurfaceContext? _shortPathDragCtx;
    private Point3d _shortPathOppositePt = Point3d.Unset;
    private Point3d _shortPathBaseMidPt = Point3d.Unset;
    private Point2d _shortPathBaseMidNorm = Point2d.Unset;
    private Point2d _shortPathDragStartNorm = Point2d.Unset;
    private Point2d _shortPathDragEndNorm = Point2d.Unset;

    public BlendHandleMouseCallback(
        RhinoDoc doc,
        BlendDisplayConduit conduit,
        Func<BlendDefinition> getDefinition,
        Func<IReadOnlyCollection<Guid>> getExcludedOsnapObjectIds,
        Action<BlendDefinition> onDefinitionEdited,
        Action onDragCompleted,
        Action onConfirmRequested,
        Action onRedrawRequested,
        Func<IReadOnlyDictionary<Guid, Brep>?>? getParentBrepOverrides = null,
        Action<BlendHandleId>? onDragStarted = null)
    {
        _doc = doc;
        _conduit = conduit;
        _getDefinition = getDefinition;
        _getExcludedOsnapObjectIds = getExcludedOsnapObjectIds;
        _onDefinitionEdited = onDefinitionEdited;
        _onDragCompleted = onDragCompleted;
        _onConfirmRequested = onConfirmRequested;
        _onRedrawRequested = onRedrawRequested;
        _getParentBrepOverrides = getParentBrepOverrides;
        _onDragStarted = onDragStarted;
    }

    protected override void OnMouseDown(MouseCallbackEventArgs e)
    {
        base.OnMouseDown(e);
        if (e.View is null)
            return;

        // Track quick right-click in the 3D viewport as Rhino-style Enter/Confirm without blocking right-drag orbit!
        if (e.MouseButton == MouseButton.Right)
        {
            if (!Command.InCommand() && _draggingHandle == BlendHandleId.None && !e.ShiftKeyDown && !e.CtrlKeyDown)
            {
                _rightClickPending = true;
                _rightDownPoint = e.ViewportPoint;
            }
            return;
        }

        if (e.MouseButton != MouseButton.Left)
            return;

        // Yield completely to active Rhino commands (e.g. Zebra, EMap, CurvatureAnalysis, EdgeContinuity)
        // so native object/edge picking is never intercepted by blend handles.
        if (Command.InCommand() && _draggingHandle == BlendHandleId.None)
            return;

        var hit = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, out int hitCvU, out int hitCvV);
        if (hit == BlendHandleId.None)
        {
            // Clicking empty viewport space (without Shift/Ctrl) clears selected CVs without interfering with Rhino camera/selection.
            if (!e.ShiftKeyDown && !e.CtrlKeyDown && (_conduit.SelectedCvU >= 0 || _conduit.SelectedCvs.Count > 0))
            {
                _conduit.ClearSelectedCvs();
                _onRedrawRequested();
            }
            return;
        }

        // Clicking an editable CV selects it (Shift toggles single CV; Ctrl selects the connecting line from last anchor CV)
        // and displays its compact Red (V) / Green (U) / [Blue (N)] 1D arrows.
        if (hit == BlendHandleId.CustomCv)
        {
            if (e.CtrlKeyDown)
            {
                if (_conduit.SelectedCvU >= 0 && _conduit.SelectedCvV >= 1 &&
                    _conduit.Output?.SolveResult.Surface is { } surf)
                {
                    AddLineConnectedCvs(
                        _conduit.SelectedCvs,
                        _conduit.SelectedCvU, _conduit.SelectedCvV,
                        hitCvU, hitCvV,
                        surf.UCount, surf.VCount - 2);
                }
                else
                {
                    _conduit.SelectedCvs.Add((hitCvU, hitCvV));
                }

                _conduit.SelectedCvU = hitCvU;
                _conduit.SelectedCvV = hitCvV;
                _conduit.HoveredCvU = hitCvU;
                _conduit.HoveredCvV = hitCvV;
                _conduit.HoveredHandle = BlendHandleId.CustomCv;
            }
            else if (e.ShiftKeyDown)
            {
                var key = (hitCvU, hitCvV);
                if (!_conduit.SelectedCvs.Add(key))
                {
                    _conduit.SelectedCvs.Remove(key);
                    if (_conduit.SelectedCvs.Count == 0)
                    {
                        _conduit.ClearSelectedCvs();
                        _conduit.HoveredHandle = BlendHandleId.None;
                    }
                    else if (_conduit.SelectedCvU == hitCvU && _conduit.SelectedCvV == hitCvV)
                    {
                        foreach (var remaining in _conduit.SelectedCvs)
                        {
                            _conduit.SelectedCvU = remaining.U;
                            _conduit.SelectedCvV = remaining.V;
                            break;
                        }
                    }
                }
                else
                {
                    _conduit.SelectedCvU = hitCvU;
                    _conduit.SelectedCvV = hitCvV;
                    _conduit.HoveredCvU = hitCvU;
                    _conduit.HoveredCvV = hitCvV;
                    _conduit.HoveredHandle = BlendHandleId.CustomCv;
                }
            }
            else
            {
                _conduit.SelectedCvs.Clear();
                _conduit.SelectedCvs.Add((hitCvU, hitCvV));
                _conduit.SelectedCvU = hitCvU;
                _conduit.SelectedCvV = hitCvV;
                _conduit.HoveredCvU = hitCvU;
                _conduit.HoveredCvV = hitCvV;
                _conduit.HoveredHandle = BlendHandleId.CustomCv;
            }

            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        // Clicking a Side 1 (Pink) / Side 2 (Yellow) flip arrow immediately toggles the corresponding side's
        // 180-degree cross-tangent departure direction and records a clean undo snapshot.
        if (hit is BlendHandleId.FlipSide1Tangent or BlendHandleId.FlipSide2Tangent)
        {
            var flipDef = _getDefinition();
            flipDef.Parameters = hit == BlendHandleId.FlipSide1Tangent
                ? flipDef.Parameters with { FlipSide1Tangent = !flipDef.Parameters.FlipSide1Tangent }
                : flipDef.Parameters with { FlipSide2Tangent = !flipDef.Parameters.FlipSide2Tangent };
            _conduit.HoveredHandle = hit;
            _onDefinitionEdited(flipDef);
            _onDragCompleted();
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        // Clicking a Side 1 / Side 2 continuity pill cycles G0 -> G1 -> G2 -> G3 -> G0 on that side.
        if (hit is BlendHandleId.Side1ContinuityPill or BlendHandleId.Side2ContinuityPill)
        {
            var contDef = _getDefinition();
            if (hit == BlendHandleId.Side1ContinuityPill)
            {
                var next = (ContinuityOrder)(((int)contDef.Parameters.Side1Continuity + 1) % 4);
                contDef.Parameters = contDef.Parameters with { Side1Continuity = next };
            }
            else
            {
                var next = (ContinuityOrder)(((int)contDef.Parameters.Side2Continuity + 1) % 4);
                contDef.Parameters = contDef.Parameters with { Side2Continuity = next };
            }

            _conduit.HoveredHandle = hit;
            _onDefinitionEdited(contDef);
            _onDragCompleted();
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        // Clicking a Start / End Flow Control pill cycles EdgeAlignMode (matching FilletMouseCallback)
        // and releases any manual range override on that end so the new flow mode responds immediately.
        if (hit is BlendHandleId.StartFlowBadge or BlendHandleId.EndFlowBadge)
        {
            var flowDef = _getDefinition();
            var fp = flowDef.Parameters;
            if (hit == BlendHandleId.StartFlowBadge)
            {
                flowDef.Parameters = fp with
                {
                    StartAlign = CycleFlowMode(fp.StartAlign),
                    Side1RangeStart = fp.FlipSide1Direction ? fp.Side1RangeStart : 0.0,
                    Side1RangeEnd = fp.FlipSide1Direction ? 1.0 : fp.Side1RangeEnd,
                    Side2RangeStart = fp.FlipSide2Direction ? fp.Side2RangeStart : 0.0,
                    Side2RangeEnd = fp.FlipSide2Direction ? 1.0 : fp.Side2RangeEnd,
                    RangeStartManual = false
                };
            }
            else
            {
                flowDef.Parameters = fp with
                {
                    EndAlign = CycleFlowMode(fp.EndAlign),
                    Side1RangeStart = fp.FlipSide1Direction ? 0.0 : fp.Side1RangeStart,
                    Side1RangeEnd = fp.FlipSide1Direction ? fp.Side1RangeEnd : 1.0,
                    Side2RangeStart = fp.FlipSide2Direction ? 0.0 : fp.Side2RangeStart,
                    Side2RangeEnd = fp.FlipSide2Direction ? fp.Side2RangeEnd : 1.0,
                    RangeEndManual = false
                };
            }

            _conduit.HoveredHandle = hit;
            _onDefinitionEdited(flowDef);
            _onDragCompleted();
            e.Cancel = true;
            _onRedrawRequested();
            return;
        }

        // Ctrl+Click on a COS mid handle resets its bow (or on a regular COS endpoint handle resets all warp offsets).
        if (e.CtrlKeyDown && IsShortPathHandle(hit))
        {
            var resetDef = _getDefinition();
            bool isS1Handle = hit is BlendHandleId.ShortPathS1Start or BlendHandleId.ShortPathS1End or BlendHandleId.ShortPathS1Mid;
            bool isMidHandle = hit is BlendHandleId.ShortPathS1Mid or BlendHandleId.ShortPathS2Mid;
            var segs = isS1Handle ? resetDef.Side1Segments : resetDef.Side2Segments;
            if (segs.Count == 1 && segs[0].IsDraggableCos &&
                (isMidHandle || (segs[0].IsRegularCos && segs[0].HasCosWarp)))
            {
                var resetSeg = isMidHandle
                    ? segs[0] with { ShortPathMidAlong = double.NaN, ShortPathMidAcross = double.NaN }
                    : segs[0] with
                    {
                        ShortPathStartU = double.NaN,
                        ShortPathStartV = double.NaN,
                        ShortPathEndU = double.NaN,
                        ShortPathEndV = double.NaN,
                        ShortPathMidAlong = double.NaN,
                        ShortPathMidAcross = double.NaN
                    };
                if (isS1Handle)
                    resetDef.Side1Segments = new List<BoundarySegmentRef> { resetSeg };
                else
                    resetDef.Side2Segments = new List<BoundarySegmentRef> { resetSeg };
                _conduit.HoveredHandle = hit;
                _onDefinitionEdited(resetDef);
                _onDragCompleted();
                e.Cancel = true;
                _onRedrawRequested();
                return;
            }
        }

        _draggingHandle = hit;
        _didEditDuringDrag = false;
        _hasLastDragSample = false;
        _conduit.ActiveHandle = hit;
        _conduit.HoveredHandle = hit;
        _onDragStarted?.Invoke(hit);
        if (!IsCustomCvAxisHandle(hit))
        {
            _conduit.ActiveCvU = -1;
            _conduit.ActiveCvV = -1;
        }

        // Snapshot reference boundary hull length at FF=1.0 so dragging FormFactor tracks cursor smoothly.
        if ((hit == BlendHandleId.FormFactor1 || hit == BlendHandleId.FormFactor2) &&
            _conduit.Output is not null && _conduit.Definition is not null)
        {
            var p = _conduit.Definition.Parameters;
            bool isS1 = hit == BlendHandleId.FormFactor1;
            Point3d origin = isS1 ? _conduit.Output.FormHandle1Origin : _conduit.Output.FormHandle2Origin;
            Vector3d axis = isS1 ? _conduit.Output.FormHandle1Axis : _conduit.Output.FormHandle2Axis;
            double baseLen = isS1 ? _conduit.Output.FormHandle1BaseLength : _conduit.Output.FormHandle2BaseLength;
            double solvedLen = isS1 ? _conduit.Output.FormHandle1SolvedLength : _conduit.Output.FormHandle2SolvedLength;

            if (p.BlendControl == BlendControlMode.FormFactor)
            {
                double currFf = System.Math.Clamp(p.UnifiedFormFactor, 0.1, 2.0);
                _ffRefLengthAt1 = System.Math.Max(solvedLen * (0.55 + 0.45 * currFf), 1e-4);
                if (e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line ffRay) &&
                    TryComputeAxisDragDistance(ffRay, origin, axis, out double initDist))
                {
                    SeedDragScalar(initDist, solvedLen);
                }
            }
            else if (e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line shRay) &&
                     TryComputeAxisDragFactor(shRay, origin, axis, baseLen, out double initFactor))
            {
                double currShape = isS1 ? p.FormFactor1 : (p.SymmetricFormFactor ? p.FormFactor1 : p.FormFactor2);
                SeedDragScalar(initFactor, currShape);
            }
        }

        // Initialize on-surface drag context when grabbing a ShortPath or Regular COS endpoint/midpoint handle.
        if (IsShortPathHandle(hit) && _conduit.Output is not null && _conduit.Definition is not null)
        {
            _shortPathDragCtx?.Dispose();
            _shortPathDragCtx = null;
            _shortPathOppositePt = Point3d.Unset;
            _shortPathBaseMidPt = Point3d.Unset;
            _shortPathBaseMidNorm = Point2d.Unset;
            _shortPathDragStartNorm = Point2d.Unset;
            _shortPathDragEndNorm = Point2d.Unset;
            _conduit.ActiveOsnapHit = null;

            bool isSide1 = hit is BlendHandleId.ShortPathS1Start or BlendHandleId.ShortPathS1End or BlendHandleId.ShortPathS1Mid;
            var segs = isSide1 ? _conduit.Definition.Side1Segments : _conduit.Definition.Side2Segments;
            if (segs.Count == 1 && segs[0].IsDraggableCos)
            {
                var overrides = _getParentBrepOverrides?.Invoke();
                Point3d initPt = _conduit.GetHandleWorldPoint(hit);
                _shortPathDragCtx = ShortPathDragSurfaceContext.Create(_doc, segs[0], initPt, overrides);
                ShortPathCosResolver.TryEvaluateDraggableCosAnchors(
                    _doc, segs[0], overrides,
                    out _, out _, out _,
                    out _shortPathBaseMidPt, out _shortPathBaseMidNorm,
                    out _shortPathDragStartNorm, out _shortPathDragEndNorm);

                if (hit is not (BlendHandleId.ShortPathS1Mid or BlendHandleId.ShortPathS2Mid))
                {
                    _shortPathOppositePt = hit switch
                    {
                        BlendHandleId.ShortPathS1Start => _conduit.Output.ShortPathS1EndPoint,
                        BlendHandleId.ShortPathS1End => _conduit.Output.ShortPathS1StartPoint,
                        BlendHandleId.ShortPathS2Start => _conduit.Output.ShortPathS2EndPoint,
                        _ => _conduit.Output.ShortPathS2StartPoint
                    };
                }
            }
        }

        // Seed Range / Parameter handles at mouse-down so DragSensitivity scales smoothly from initial position.
        if ((hit is BlendHandleId.Side1RangeStart or BlendHandleId.Side1RangeEnd or BlendHandleId.Side2RangeStart or BlendHandleId.Side2RangeEnd
                or BlendHandleId.Side1ParamStart or BlendHandleId.Side1ParamEnd or BlendHandleId.Side2ParamStart or BlendHandleId.Side2ParamEnd) &&
            _conduit.Output is not null && _conduit.Definition is not null &&
            e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line crvRay))
        {
            var outp = _conduit.Output;
            var p = _conduit.Definition.Parameters;
            Curve? targetCrv = hit switch
            {
                BlendHandleId.Side1RangeStart or BlendHandleId.Side1RangeEnd => outp.FullEdgeCurve1,
                BlendHandleId.Side2RangeStart or BlendHandleId.Side2RangeEnd => outp.FullEdgeCurve2,
                BlendHandleId.Side1ParamStart => outp.ParamSlideCurve1Start ?? outp.ParamSlideCurve1,
                BlendHandleId.Side1ParamEnd => outp.ParamSlideCurve1End ?? outp.ParamSlideCurve1,
                BlendHandleId.Side2ParamStart => outp.ParamSlideCurve2Start ?? outp.ParamSlideCurve2,
                _ => outp.ParamSlideCurve2End ?? outp.ParamSlideCurve2
            };
            bool byLen = hit is BlendHandleId.Side1RangeStart or BlendHandleId.Side1RangeEnd or BlendHandleId.Side2RangeStart or BlendHandleId.Side2RangeEnd;
            double initVal = hit switch
            {
                BlendHandleId.Side1RangeStart => outp.ResolvedSide1RangeStart,
                BlendHandleId.Side1RangeEnd => outp.ResolvedSide1RangeEnd,
                BlendHandleId.Side2RangeStart => outp.ResolvedSide2RangeStart,
                BlendHandleId.Side2RangeEnd => outp.ResolvedSide2RangeEnd,
                BlendHandleId.Side1ParamStart or BlendHandleId.Side1ParamEnd => p.Side1Parameter,
                _ => p.Side2Parameter
            };
            if (byLen)
            {
                bool isS1 = hit is BlendHandleId.Side1RangeStart or BlendHandleId.Side1RangeEnd;
                _rangeDragOtherSideStart = isS1 ? outp.ResolvedSide2RangeStart : outp.ResolvedSide1RangeStart;
                _rangeDragOtherSideEnd = isS1 ? outp.ResolvedSide2RangeEnd : outp.ResolvedSide1RangeEnd;
                _rangeDragSameSideOpposite = hit switch
                {
                    BlendHandleId.Side1RangeStart => outp.ResolvedSide1RangeEnd,
                    BlendHandleId.Side1RangeEnd => outp.ResolvedSide1RangeStart,
                    BlendHandleId.Side2RangeStart => outp.ResolvedSide2RangeEnd,
                    _ => outp.ResolvedSide2RangeStart
                };

                bool isBlendEnd = hit switch
                {
                    BlendHandleId.Side1RangeStart => p.FlipSide1Direction,
                    BlendHandleId.Side1RangeEnd => !p.FlipSide1Direction,
                    BlendHandleId.Side2RangeStart => p.FlipSide2Direction,
                    _ => !p.FlipSide2Direction
                };
                Point3d oppPt = isS1
                    ? (isBlendEnd
                        ? (p.FlipSide2Direction ? outp.Side2StartPoint : outp.Side2EndPoint)
                        : (p.FlipSide2Direction ? outp.Side2EndPoint : outp.Side2StartPoint))
                    : (isBlendEnd
                        ? (p.FlipSide1Direction ? outp.Side1StartPoint : outp.Side1EndPoint)
                        : (p.FlipSide1Direction ? outp.Side1EndPoint : outp.Side1StartPoint));

                _wasRangeSnappedLastFrame = false;
                _conduit.ActiveOsnapHit = null;
                _osnap.BuildCandidates(
                    _doc,
                    targetCrv,
                    byArcLength: true,
                    oppositePoint: oppPt.IsValid ? oppPt : null,
                    excludeObjectIds: _getExcludedOsnapObjectIds());
            }
            if (TryProjectRayToCurveFraction(crvRay, targetCrv, byLen, out double initFrac))
                SeedDragScalar(initFrac, initVal);
        }

        // Anchor 1:1 smooth Crown dragging without initial jump regardless of whether user grabbed the disk or arrow tip.
        if (hit == BlendHandleId.Crown && _conduit.Output is not null &&
            e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line initRay))
        {
            _crownDragOrigin = _conduit.Output.CrownBaseOrigin;
            _crownDragAxis = _conduit.Output.CrownAxis;
            _crownDragMidChord = System.Math.Max(_conduit.Output.CrownMidChord, 1e-4);
            if (TryComputeSignedAxisProjection(initRay, _crownDragOrigin, _crownDragAxis, out double initProj))
                SeedDragScalar(initProj, _conduit.Output.CrownSignedHeight);
        }

        // Snapshot Custom (VSR) corner protractor dial for jump-free tangent-plane rotation.
        if (IsCustomAngleHandle(hit) && _conduit.Output is not null &&
            e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line angRay))
        {
            _angleDragAnchor = _conduit.GetCustomAngleAnchor(hit);
            Plane pTan = new(_angleDragAnchor.Origin, _angleDragAnchor.BaseDir, _angleDragAnchor.BaseOrthoDir);
            if (TryIntersectRayPlane(angRay, pTan, out Point3d hitPt))
            {
                Vector3d v = hitPt - _angleDragAnchor.Origin;
                double cursorDeg = System.Math.Atan2(
                    Vector3d.Multiply(v, _angleDragAnchor.BaseOrthoDir),
                    Vector3d.Multiply(v, _angleDragAnchor.BaseDir)) * (180.0 / System.Math.PI);
                SeedDragScalar(cursorDeg, _angleDragAnchor.AngleOffsetDeg);
            }
        }

        // Snapshot Custom (VSR) yellow station arrow for jump-free scaling.
        if (IsCustomScaleHandle(hit) && _conduit.Output is not null &&
            e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line scRay))
        {
            var arr = _conduit.GetCustomArrowAnchor(hit);
            _stationDragOrigin = arr.Origin;
            _stationDragAxis = arr.Axis;
            _stationDragBaseLen1 = System.Math.Max(arr.BaseLengthAtScale1 * BlendDisplayConduit.CustomScaleArrowDisplayRatio, 1e-4);
            if (TryComputeAxisDragDistance(scRay, arr.Origin, arr.Axis, out double initDist))
                SeedDragScalar(initDist, arr.SolvedLength * BlendDisplayConduit.CustomScaleArrowDisplayRatio);
        }

        // Snapshot 1D CV axis drag (Red = V-Hull, Green = U-Hull, Blue = Normal) across all selected CVs.
        if (IsCustomCvAxisHandle(hit) && _conduit.Output is not null && _conduit.Definition is not null &&
            _conduit.TryGetActiveCvGizmoAxes(
                out int gi, out int gj, out Point3d gOrigin,
                out Vector3d gV, out Vector3d gU, out Vector3d gN,
                out bool locked, out _) &&
            e.View.ActiveViewport.GetFrustumLine(e.ViewportPoint.X, e.ViewportPoint.Y, out Line axisRay))
        {
            var surf = _conduit.Output.SolveResult.Surface;
            var baseCps = _conduit.Output.SolveResult.BaseControlPoints ?? surf.ControlPoints;

            _cvDragU = gi;
            _cvDragV = gj;
            if (!_conduit.SelectedCvs.Contains((gi, gj)))
            {
                _conduit.SelectedCvs.Clear();
                _conduit.SelectedCvs.Add((gi, gj));
            }
            _conduit.SelectedCvU = gi;
            _conduit.SelectedCvV = gj;
            _conduit.ActiveCvU = gi;
            _conduit.ActiveCvV = gj;

            _cvDragStartPos = gOrigin;
            _cvDragAxis = hit switch
            {
                BlendHandleId.CustomCvAxisV => gV,
                BlendHandleId.CustomCvAxisU => gU,
                _ => gN
            };

            _cvDragItems.Clear();
            int lastV = surf.VCount - 1;
            foreach (var (u, v) in _conduit.SelectedCvs)
            {
                if (u < 0 || u >= surf.UCount || v <= 0 || v >= lastV)
                    continue;

                SingleSpanBlendSolver.GetCvLocalFrame(
                    _conduit.Output.Side1Input, _conduit.Output.Side2Input, surf, _conduit.Definition.Parameters,
                    u, v,
                    out Vec3 cDir, out Vec3 eDir, out Vec3 nDir, out bool frameLocked);

                SingleSpanBlendSolver.GetCvHullAxes(
                    _conduit.Output.Side1Input, _conduit.Output.Side2Input, surf, _conduit.Definition.Parameters,
                    u, v,
                    out Vec3 vHull, out Vec3 uHull, out Vec3 nHull, out _);

                Vector3d localAxis = hit switch
                {
                    BlendHandleId.CustomCvAxisV => RhinoEdgeSampler.ToVector3d(vHull),
                    BlendHandleId.CustomCvAxisU => RhinoEdgeSampler.ToVector3d(uHull),
                    _ => RhinoEdgeSampler.ToVector3d(nHull)
                };
                if (Vector3d.Multiply(localAxis, _cvDragAxis) < 0.0)
                    localAxis = -localAxis;

                _cvDragItems.Add(new CvDragItem(
                    u, v,
                    RhinoEdgeSampler.ToPoint3d(baseCps[u, v]),
                    RhinoEdgeSampler.ToPoint3d(surf.ControlPoints[u, v]),
                    localAxis,
                    RhinoEdgeSampler.ToVector3d(cDir),
                    RhinoEdgeSampler.ToVector3d(eDir),
                    RhinoEdgeSampler.ToVector3d(nDir),
                    frameLocked));
            }

            if (TryComputeSignedAxisProjection(axisRay, _cvDragStartPos, _cvDragAxis, out double initAxisProj))
                SeedDragScalar(initAxisProj, 0.0);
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

        if (_draggingHandle == BlendHandleId.None)
        {
            if (Command.InCommand())
                return;

            if (_hoverThrottle.ElapsedMilliseconds < HoverHitTestIntervalMs)
                return;
            _hoverThrottle.Restart();

            var hover = HitTestHandles(e.View.ActiveViewport, e.ViewportPoint.X, e.ViewportPoint.Y, out int hoverCvU, out int hoverCvV);
            if (hover != _conduit.HoveredHandle || hoverCvU != _conduit.HoveredCvU || hoverCvV != _conduit.HoveredCvV)
            {
                _conduit.HoveredHandle = hover;
                _conduit.HoveredCvU = hoverCvU;
                _conduit.HoveredCvV = hoverCvV;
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
            if (!Command.InCommand() && _draggingHandle == BlendHandleId.None &&
                !e.ShiftKeyDown && !e.CtrlKeyDown && dx * dx + dy * dy <= RightClickMaxMovePxSq)
            {
                e.Cancel = true;
                Eto.Forms.Application.Instance.AsyncInvoke(_onConfirmRequested);
            }
            return;
        }

        if (e.MouseButton == MouseButton.Left && _draggingHandle != BlendHandleId.None)
        {
            bool edited = _didEditDuringDrag;
            _draggingHandle = BlendHandleId.None;
            _didEditDuringDrag = false;
            _hasLastDragSample = false;
            _wasRangeSnappedLastFrame = false;
            _osnap.Clear();
            _shortPathDragCtx?.Dispose();
            _shortPathDragCtx = null;
            _shortPathOppositePt = Point3d.Unset;
            _shortPathBaseMidPt = Point3d.Unset;
            _shortPathBaseMidNorm = Point2d.Unset;
            _conduit.ActiveOsnapHit = null;
            _conduit.ActiveHandle = BlendHandleId.None;
            _conduit.ActiveCvU = -1;
            _conduit.ActiveCvV = -1;
            _cvDragItems.Clear();
            e.Cancel = true;

            if (edited)
                _onDragCompleted();
            else
                _onRedrawRequested();
        }
    }

    private BlendHandleId HitTestHandles(RhinoViewport viewport, double screenX, double screenY, out int hitCvU, out int hitCvV)
    {
        hitCvU = -1;
        hitCvV = -1;
        if (_conduit.Output is null || _conduit.Definition is null)
            return BlendHandleId.None;

        var p = _conduit.Definition.Parameters;
        bool s1HasSrf = false;
        foreach (var s in _conduit.Output.Side1Input.Samples)
        {
            if (s.HasSurface) { s1HasSrf = true; break; }
        }
        bool s2HasSrf = false;
        foreach (var s in _conduit.Output.Side2Input.Samples)
        {
            if (s.HasSurface) { s2HasSrf = true; break; }
        }

        // Priority 0 (highest): Clickable 2D HUD Continuity Pills & Start/End Flow Control Pills (matching FilletMouseCallback).
        if (_conduit.Definition.ShowContinuityLabels)
        {
            if (s1HasSrf &&
                _conduit.TryGetContinuityPillRect(viewport, isSide1: true, out RectangleF r1, out _, out _) &&
                r1.Contains((float)screenX, (float)screenY))
            {
                return BlendHandleId.Side1ContinuityPill;
            }

            if (s2HasSrf &&
                _conduit.TryGetContinuityPillRect(viewport, isSide1: false, out RectangleF r2, out _, out _) &&
                r2.Contains((float)screenX, (float)screenY))
            {
                return BlendHandleId.Side2ContinuityPill;
            }
        }

        if (_conduit.TryGetFlowBadgeRect(viewport, BlendHandleId.StartFlowBadge, out RectangleF rsFlow, out _, out _, out _, out _) &&
            rsFlow.Contains((float)screenX, (float)screenY))
        {
            return BlendHandleId.StartFlowBadge;
        }

        if (_conduit.TryGetFlowBadgeRect(viewport, BlendHandleId.EndFlowBadge, out RectangleF reFlow, out _, out _, out _, out _) &&
            reFlow.Contains((float)screenX, (float)screenY))
        {
            return BlendHandleId.EndFlowBadge;
        }

        bool isCustom = p.BlendControl == BlendControlMode.Custom;
        BlendHandleId best = BlendHandleId.None;
        double bestDist = HitRadiusPixels;

        bool isPerspective = viewport.IsPerspectiveProjection;
        Point3d camLoc = viewport.CameraLocation;
        Vector3d camDir = viewport.CameraDirection;

        bool IsPointInFrontOfCamera(Point3d worldPt)
        {
            if (!worldPt.IsValid)
                return false;
            if (!isPerspective)
                return true;
            return Vector3d.Multiply(worldPt - camLoc, camDir) > 0.0;
        }

        void Test(BlendHandleId id, bool enabled)
        {
            if (!enabled) return;
            Point3d worldPt = _conduit.GetHandleWorldPoint(id);
            if (!IsPointInFrontOfCamera(worldPt)) return;

            Point2d clientPt = viewport.WorldToClient(worldPt);
            double dx = clientPt.X - screenX;
            double dy = clientPt.Y - screenY;
            double dist = System.Math.Sqrt(dx * dx + dy * dy);
            if (dist < bestDist)
            {
                bestDist = dist;
                best = id;
            }
        }

        if (isCustom)
        {
            // Priority 1: Bidirectional Red (V-hull) / Green (U-hull) / Blue (N) axis tips of the active CV gizmo!
            if (_conduit.TryGetActiveCvGizmoAxes(
                    out int gi, out int gj, out Point3d gOrigin,
                    out Vector3d gV, out Vector3d gU, out Vector3d gN,
                    out bool gNormalLocked, out double gLen))
            {
                int foundAxisU = -1;
                int foundAxisV = -1;

                void TestAxis(BlendHandleId axisId, Vector3d axis, double halfLen)
                {
                    Point3d pPos = gOrigin + axis * halfLen;
                    Point3d pNeg = gOrigin - axis * halfLen;
                    bool originVisible = IsPointInFrontOfCamera(gOrigin);
                    bool posVisible = IsPointInFrontOfCamera(pPos);
                    bool negVisible = IsPointInFrontOfCamera(pNeg);
                    if (!posVisible && !negVisible)
                        return;

                    double d = double.MaxValue;
                    Point2d cOrigin = originVisible ? viewport.WorldToClient(gOrigin) : Point2d.Unset;
                    if (posVisible)
                    {
                        Point2d cPos = viewport.WorldToClient(pPos);
                        d = System.Math.Min(d, Dist2D(cPos.X - screenX, cPos.Y - screenY));
                        // Also test distance to the outer half of each arrow shaft so grabbing the arrow is super easy.
                        if (originVisible)
                        {
                            d = System.Math.Min(d, DistanceToSegment2D(screenX, screenY,
                                cOrigin.X + (cPos.X - cOrigin.X) * 0.35, cOrigin.Y + (cPos.Y - cOrigin.Y) * 0.35, cPos.X, cPos.Y));
                        }
                    }
                    if (negVisible)
                    {
                        Point2d cNeg = viewport.WorldToClient(pNeg);
                        d = System.Math.Min(d, Dist2D(cNeg.X - screenX, cNeg.Y - screenY));
                        if (originVisible)
                        {
                            d = System.Math.Min(d, DistanceToSegment2D(screenX, screenY,
                                cOrigin.X + (cNeg.X - cOrigin.X) * 0.35, cOrigin.Y + (cNeg.Y - cOrigin.Y) * 0.35, cNeg.X, cNeg.Y));
                        }
                    }

                    if (d < bestDist)
                    {
                        bestDist = d;
                        best = axisId;
                        foundAxisU = gi;
                        foundAxisV = gj;
                    }
                }

                TestAxis(BlendHandleId.CustomCvAxisV, gV, gLen);
                TestAxis(BlendHandleId.CustomCvAxisU, gU, gLen);
                if (!gNormalLocked)
                    TestAxis(BlendHandleId.CustomCvAxisN, gN, gLen * 0.9);

                if (foundAxisU >= 0)
                {
                    hitCvU = foundAxisU;
                    hitCvV = foundAxisV;
                }
            }

            bool s1G1 = p.Side1Continuity >= ContinuityOrder.G1;
            bool s2G1 = p.Side2Continuity >= ContinuityOrder.G1;
            Test(BlendHandleId.CustomAngleS1Start, s1G1);
            Test(BlendHandleId.CustomAngleS1End, s1G1);
            Test(BlendHandleId.CustomAngleS2Start, s2G1);
            Test(BlendHandleId.CustomAngleS2End, s2G1);
            Test(BlendHandleId.CustomScaleS1Start, s1G1);
            Test(BlendHandleId.CustomScaleS1Mid, s1G1);
            Test(BlendHandleId.CustomScaleS1End, s1G1);
            Test(BlendHandleId.CustomScaleS2Start, s2G1);
            Test(BlendHandleId.CustomScaleS2Mid, s2G1);
            Test(BlendHandleId.CustomScaleS2End, s2G1);
        }
        else
        {
            Test(BlendHandleId.FormFactor1, p.Side1Continuity >= ContinuityOrder.G1);
            Test(BlendHandleId.FormFactor2, p.Side2Continuity >= ContinuityOrder.G1);
        }

        // Hit-test clickable red cross-tangent flip arrows and Alias blue bidirectional Range / Parameter arrows
        // along their full screen-space shaft + arrowheads.
        void TestSegmentHandle(BlendHandleId id, bool enabled, Point3d segStart, Point3d segEnd, double maxHitPx = 14.0)
        {
            if (!enabled) return;
            if (!IsPointInFrontOfCamera(segStart) || !IsPointInFrontOfCamera(segEnd)) return;
            Point2d cA = viewport.WorldToClient(segStart);
            Point2d cB = viewport.WorldToClient(segEnd);
            double dist = DistanceToSegment2D(screenX, screenY, cA.X, cA.Y, cB.X, cB.Y);
            if (dist < maxHitPx && dist < bestDist)
            {
                bestDist = dist;
                best = id;
            }
        }

        void TestBlueArrowHandle(BlendHandleId id, bool enabled)
        {
            if (!enabled) return;
            if (_conduit.TryGetBlueArrowGeometry(viewport, id, out Point3d center, out Vector3d axis, out double halfLen))
                TestSegmentHandle(id, true, center - axis * halfLen, center + axis * halfLen, maxHitPx: 15.0);
        }

        TestBlueArrowHandle(BlendHandleId.Side1RangeStart, p.ModifyRange);
        TestBlueArrowHandle(BlendHandleId.Side1RangeEnd, p.ModifyRange);
        TestBlueArrowHandle(BlendHandleId.Side2RangeStart, p.ModifyRange);
        TestBlueArrowHandle(BlendHandleId.Side2RangeEnd, p.ModifyRange);
        TestBlueArrowHandle(BlendHandleId.Side1ParamStart, p.ModifyParameter);
        TestBlueArrowHandle(BlendHandleId.Side1ParamEnd, p.ModifyParameter);
        TestBlueArrowHandle(BlendHandleId.Side2ParamStart, p.ModifyParameter);
        TestBlueArrowHandle(BlendHandleId.Side2ParamEnd, p.ModifyParameter);
        Test(BlendHandleId.Crown, p.CrownMode != CrownMode.Off);

        if (_conduit.Output.Side1IsShortPathCos)
        {
            Test(BlendHandleId.ShortPathS1Start, true);
            Test(BlendHandleId.ShortPathS1End, true);
            Test(BlendHandleId.ShortPathS1Mid, true);
        }
        if (_conduit.Output.Side2IsShortPathCos)
        {
            Test(BlendHandleId.ShortPathS2Start, true);
            Test(BlendHandleId.ShortPathS2End, true);
            Test(BlendHandleId.ShortPathS2Mid, true);
        }

        if (s1HasSrf && p.Side1Continuity >= ContinuityOrder.G1 &&
            _conduit.Output.FlipTan1Origin.IsValid && _conduit.Output.FlipTan1Direction.IsValid)
        {
            Vector3d d1 = _conduit.Output.FlipTan1Direction;
            if (d1.Unitize())
            {
                double len1 = BlendDisplayConduit.ComputeHandleWorldLength(
                    viewport, _conduit.Output.FlipTan1Origin, _conduit.Output.FlipTan1Length, BlendDisplayConduit.FlipArrowTargetPixels);
                TestSegmentHandle(
                    BlendHandleId.FlipSide1Tangent,
                    true,
                    _conduit.Output.FlipTan1Origin,
                    _conduit.Output.FlipTan1Origin + d1 * len1,
                    maxHitPx: 16.0);
            }
        }

        if (s2HasSrf && p.Side2Continuity >= ContinuityOrder.G1 &&
            _conduit.Output.FlipTan2Origin.IsValid && _conduit.Output.FlipTan2Direction.IsValid)
        {
            Vector3d d2 = _conduit.Output.FlipTan2Direction;
            if (d2.Unitize())
            {
                double len2 = BlendDisplayConduit.ComputeHandleWorldLength(
                    viewport, _conduit.Output.FlipTan2Origin, _conduit.Output.FlipTan2Length, BlendDisplayConduit.FlipArrowTargetPixels);
                TestSegmentHandle(
                    BlendHandleId.FlipSide2Tangent,
                    true,
                    _conduit.Output.FlipTan2Origin,
                    _conduit.Output.FlipTan2Origin + d2 * len2,
                    maxHitPx: 16.0);
            }
        }

        // Also allow grabbing the blue Crown anchor disk directly on the surface.
        if (p.CrownMode != CrownMode.Off && IsPointInFrontOfCamera(_conduit.Output.CrownSurfacePoint))
        {
            Point2d diskPt = viewport.WorldToClient(_conduit.Output.CrownSurfacePoint);
            double dx = diskPt.X - screenX;
            double dy = diskPt.Y - screenY;
            double dist = System.Math.Sqrt(dx * dx + dy * dy);
            if (dist < bestDist)
            {
                bestDist = dist;
                best = BlendHandleId.Crown;
            }
        }

        // In Custom (VSR) mode on a single surface, hit-test all editable interior CVs (0 < j < VCount - 1)
        // and let direct CV clicks win over adjacent edge handles whenever no CV axis gizmo arm was hit.
        if (isCustom && !IsCustomCvAxisHandle(best) && !IsShortPathHandle(best) && _conduit.Output.SolveResult.PatchSurfaces is not { Count: > 1 })
        {
            var surf = _conduit.Output.SolveResult.Surface;
            double bestCvDist = 14.0;
            int candU = -1;
            int candV = -1;
            for (int i = 0; i < surf.UCount; i++)
            {
                for (int j = 1; j < surf.VCount - 1; j++)
                {
                    Point3d pt = RhinoEdgeSampler.ToPoint3d(surf.ControlPoints[i, j]);
                    if (!IsPointInFrontOfCamera(pt)) continue;
                    Point2d cPt = viewport.WorldToClient(pt);
                    double dx = cPt.X - screenX;
                    double dy = cPt.Y - screenY;
                    double dist = System.Math.Sqrt(dx * dx + dy * dy);
                    if (dist < bestCvDist)
                    {
                        bestCvDist = dist;
                        candU = i;
                        candV = j;
                    }
                }
            }

            if (candU >= 0 && (best == BlendHandleId.None || bestCvDist < bestDist || (bestCvDist <= 10.0 && bestCvDist <= bestDist + 2.0)))
            {
                best = BlendHandleId.CustomCv;
                hitCvU = candU;
                hitCvV = candV;
            }
        }

        return best;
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
        double minVal = double.NegativeInfinity,
        double maxVal = double.PositiveInfinity,
        bool isAngleDeg = false)
    {
        if (!_hasLastDragSample)
        {
            SeedDragScalar(rawScalar, System.Math.Clamp(fallbackInitial, minVal, maxVal));
            return _accumulatedScalar;
        }

        double delta = isAngleDeg
            ? WrapSignedDegrees(rawScalar - _lastRawScalar)
            : (rawScalar - _lastRawScalar);
        _lastRawScalar = rawScalar;
        // Clamp after applying sensitivity so Ctrl fine-tune never hits a premature wall
        // and over-dragging past [minVal, maxVal] never accumulates windup.
        _accumulatedScalar = System.Math.Clamp(_accumulatedScalar + delta * sensitivity, minVal, maxVal);
        return _accumulatedScalar;
    }

    private bool TryResolveRangeDragFraction(
        RhinoViewport viewport,
        double screenX,
        double screenY,
        Line mouseRay,
        Curve? edgeCurve,
        double currentResolvedFrac,
        double sensitivity,
        double minVal,
        double maxVal,
        out double resultFrac)
    {
        resultFrac = currentResolvedFrac;

        if (CurveDragOsnapHelper.IsOsnapEnabledNow() &&
            _osnap.TrySnap(viewport, screenX, screenY, CurveDragOsnapHelper.DefaultSnapRadiusPx, ModelAidSettings.OsnapModes, out CurveOsnapHit hit) &&
            hit.Fraction >= minVal - 1e-6 &&
            hit.Fraction <= maxVal + 1e-6)
        {
            _conduit.ActiveOsnapHit = hit;
            _wasRangeSnappedLastFrame = true;
            resultFrac = System.Math.Clamp(hit.Fraction, minVal, maxVal);
            return true;
        }

        _conduit.ActiveOsnapHit = null;
        if (!TryProjectRayToCurveFraction(mouseRay, edgeCurve, byLength: true, out double frac))
            return false;

        if (_wasRangeSnappedLastFrame)
        {
            // Re-seed seamlessly when leaving an Osnap lock so there is zero jump on unsnap.
            _wasRangeSnappedLastFrame = false;
            SeedDragScalar(frac, currentResolvedFrac);
        }

        resultFrac = AdvanceScaledScalar(frac, currentResolvedFrac, sensitivity, minVal, maxVal);
        return true;
    }

    private void NotifyDragEdit(BlendDefinition def)
    {
        _didEditDuringDrag = true;
        _onDefinitionEdited(def);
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
        double sens = BlendDefinition.ComputeDragSensitivityMultiplier(def.DragSensitivity)
            * (ctrlHeld ? CtrlFineMultiplier : 1.0);

        switch (_draggingHandle)
        {
            case BlendHandleId.FormFactor1:
            {
                if (p.BlendControl == BlendControlMode.FormFactor)
                {
                    if (TryComputeAxisDragDistance(mouseRay, output.FormHandle1Origin, output.FormHandle1Axis, out double rawDist))
                    {
                        double minLen = System.Math.Max(_ffRefLengthAt1 / 1.45, 1e-4);
                        double maxLen = System.Math.Max(_ffRefLengthAt1 / 0.595, minLen + 1e-4);
                        double draggedLen = AdvanceScaledScalar(rawDist, output.FormHandle1SolvedLength, sens, minLen, maxLen);
                        double newFf = ComputeInverseFormFactor(draggedLen, _ffRefLengthAt1);
                        def.Parameters = p with { UnifiedFormFactor = newFf };
                        NotifyDragEdit(def);
                    }
                }
                else if (TryComputeAxisDragFactor(mouseRay, output.FormHandle1Origin, output.FormHandle1Axis, output.FormHandle1BaseLength, out double rawShape))
                {
                    double scaled = AdvanceScaledScalar(rawShape, p.FormFactor1, sens, 0.10, 4.00);
                    double newShape = System.Math.Round(scaled, 3);
                    bool sync = shiftHeld || p.SymmetricFormFactor;
                    def.Parameters = p with { FormFactor1 = newShape, FormFactor2 = sync ? newShape : p.FormFactor2 };
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.FormFactor2:
            {
                if (p.BlendControl == BlendControlMode.FormFactor)
                {
                    if (TryComputeAxisDragDistance(mouseRay, output.FormHandle2Origin, output.FormHandle2Axis, out double rawDist))
                    {
                        double minLen = System.Math.Max(_ffRefLengthAt1 / 1.45, 1e-4);
                        double maxLen = System.Math.Max(_ffRefLengthAt1 / 0.595, minLen + 1e-4);
                        double draggedLen = AdvanceScaledScalar(rawDist, output.FormHandle2SolvedLength, sens, minLen, maxLen);
                        double newFf = ComputeInverseFormFactor(draggedLen, _ffRefLengthAt1);
                        def.Parameters = p with { UnifiedFormFactor = newFf };
                        NotifyDragEdit(def);
                    }
                }
                else if (TryComputeAxisDragFactor(mouseRay, output.FormHandle2Origin, output.FormHandle2Axis, output.FormHandle2BaseLength, out double rawShape))
                {
                    double curShape2 = p.SymmetricFormFactor ? p.FormFactor1 : p.FormFactor2;
                    double scaled = AdvanceScaledScalar(rawShape, curShape2, sens, 0.10, 4.00);
                    double newShape = System.Math.Round(scaled, 3);
                    bool sync = shiftHeld || p.SymmetricFormFactor;
                    def.Parameters = p with { FormFactor1 = sync ? newShape : p.FormFactor1, FormFactor2 = newShape };
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.Side1RangeStart:
            {
                double maxStart = System.Math.Max(0.0, _rangeDragSameSideOpposite - 0.02);
                if (TryResolveRangeDragFraction(viewport, screenX, screenY, mouseRay, output.FullEdgeCurve1, output.ResolvedSide1RangeStart, sens, 0.0, maxStart, out double scaled))
                {
                    bool controlsBlendEnd = p.FlipSide1Direction;
                    def.Parameters = controlsBlendEnd
                        ? p with
                        {
                            Side1RangeStart = scaled,
                            Side2RangeStart = p.FlipSide2Direction ? (p.RangeEndManual ? p.Side2RangeStart : _rangeDragOtherSideStart) : p.Side2RangeStart,
                            Side2RangeEnd = p.FlipSide2Direction ? p.Side2RangeEnd : (p.RangeEndManual ? p.Side2RangeEnd : _rangeDragOtherSideEnd),
                            RangeEndManual = true
                        }
                        : p with
                        {
                            Side1RangeStart = scaled,
                            Side2RangeStart = p.FlipSide2Direction ? p.Side2RangeStart : (p.RangeStartManual ? p.Side2RangeStart : _rangeDragOtherSideStart),
                            Side2RangeEnd = p.FlipSide2Direction ? (p.RangeStartManual ? p.Side2RangeEnd : _rangeDragOtherSideEnd) : p.Side2RangeEnd,
                            RangeStartManual = true
                        };
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.Side1RangeEnd:
            {
                double minEnd = System.Math.Min(1.0, _rangeDragSameSideOpposite + 0.02);
                if (TryResolveRangeDragFraction(viewport, screenX, screenY, mouseRay, output.FullEdgeCurve1, output.ResolvedSide1RangeEnd, sens, minEnd, 1.0, out double scaled))
                {
                    bool controlsBlendStart = p.FlipSide1Direction;
                    def.Parameters = controlsBlendStart
                        ? p with
                        {
                            Side1RangeEnd = scaled,
                            Side2RangeStart = p.FlipSide2Direction ? p.Side2RangeStart : (p.RangeStartManual ? p.Side2RangeStart : _rangeDragOtherSideStart),
                            Side2RangeEnd = p.FlipSide2Direction ? (p.RangeStartManual ? p.Side2RangeEnd : _rangeDragOtherSideEnd) : p.Side2RangeEnd,
                            RangeStartManual = true
                        }
                        : p with
                        {
                            Side1RangeEnd = scaled,
                            Side2RangeStart = p.FlipSide2Direction ? (p.RangeEndManual ? p.Side2RangeStart : _rangeDragOtherSideStart) : p.Side2RangeStart,
                            Side2RangeEnd = p.FlipSide2Direction ? p.Side2RangeEnd : (p.RangeEndManual ? p.Side2RangeEnd : _rangeDragOtherSideEnd),
                            RangeEndManual = true
                        };
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.Side2RangeStart:
            {
                double maxStart = System.Math.Max(0.0, _rangeDragSameSideOpposite - 0.02);
                if (TryResolveRangeDragFraction(viewport, screenX, screenY, mouseRay, output.FullEdgeCurve2, output.ResolvedSide2RangeStart, sens, 0.0, maxStart, out double scaled))
                {
                    bool controlsBlendEnd = p.FlipSide2Direction;
                    def.Parameters = controlsBlendEnd
                        ? p with
                        {
                            Side2RangeStart = scaled,
                            Side1RangeStart = p.FlipSide1Direction ? (p.RangeEndManual ? p.Side1RangeStart : _rangeDragOtherSideStart) : p.Side1RangeStart,
                            Side1RangeEnd = p.FlipSide1Direction ? p.Side1RangeEnd : (p.RangeEndManual ? p.Side1RangeEnd : _rangeDragOtherSideEnd),
                            RangeEndManual = true
                        }
                        : p with
                        {
                            Side2RangeStart = scaled,
                            Side1RangeStart = p.FlipSide1Direction ? p.Side1RangeStart : (p.RangeStartManual ? p.Side1RangeStart : _rangeDragOtherSideStart),
                            Side1RangeEnd = p.FlipSide1Direction ? (p.RangeStartManual ? p.Side1RangeEnd : _rangeDragOtherSideEnd) : p.Side1RangeEnd,
                            RangeStartManual = true
                        };
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.Side2RangeEnd:
            {
                double minEnd = System.Math.Min(1.0, _rangeDragSameSideOpposite + 0.02);
                if (TryResolveRangeDragFraction(viewport, screenX, screenY, mouseRay, output.FullEdgeCurve2, output.ResolvedSide2RangeEnd, sens, minEnd, 1.0, out double scaled))
                {
                    bool controlsBlendStart = p.FlipSide2Direction;
                    def.Parameters = controlsBlendStart
                        ? p with
                        {
                            Side2RangeEnd = scaled,
                            Side1RangeStart = p.FlipSide1Direction ? p.Side1RangeStart : (p.RangeStartManual ? p.Side1RangeStart : _rangeDragOtherSideStart),
                            Side1RangeEnd = p.FlipSide1Direction ? (p.RangeStartManual ? p.Side1RangeEnd : _rangeDragOtherSideEnd) : p.Side1RangeEnd,
                            RangeStartManual = true
                        }
                        : p with
                        {
                            Side2RangeEnd = scaled,
                            Side1RangeStart = p.FlipSide1Direction ? (p.RangeEndManual ? p.Side1RangeStart : _rangeDragOtherSideStart) : p.Side1RangeStart,
                            Side1RangeEnd = p.FlipSide1Direction ? p.Side1RangeEnd : (p.RangeEndManual ? p.Side1RangeEnd : _rangeDragOtherSideEnd),
                            RangeEndManual = true
                        };
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.Side1ParamStart:
            case BlendHandleId.Side1ParamEnd:
            {
                Curve? slideCrv = _draggingHandle == BlendHandleId.Side1ParamStart
                    ? (output.ParamSlideCurve1Start ?? output.ParamSlideCurve1)
                    : (output.ParamSlideCurve1End ?? output.ParamSlideCurve1);
                if (TryProjectRayToCurveFraction(mouseRay, slideCrv, byLength: false, out double frac))
                {
                    double scaled = AdvanceScaledScalar(frac, p.Side1Parameter, sens, 0.0, 0.90);
                    def.Parameters = p with { Side1Parameter = scaled };
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.Side2ParamStart:
            case BlendHandleId.Side2ParamEnd:
            {
                Curve? slideCrv = _draggingHandle == BlendHandleId.Side2ParamStart
                    ? (output.ParamSlideCurve2Start ?? output.ParamSlideCurve2)
                    : (output.ParamSlideCurve2End ?? output.ParamSlideCurve2);
                if (TryProjectRayToCurveFraction(mouseRay, slideCrv, byLength: false, out double frac))
                {
                    double scaled = AdvanceScaledScalar(frac, p.Side2Parameter, sens, 0.0, 0.90);
                    def.Parameters = p with { Side2Parameter = scaled };
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.Crown:
            {
                if (TryComputeSignedAxisProjection(mouseRay, _crownDragOrigin, _crownDragAxis, out double proj))
                {
                    double maxHeight = p.CrownMode == CrownMode.Proportional
                        ? 0.50 * _crownDragMidChord
                        : 50.0;
                    double signedHeight = AdvanceScaledScalar(proj, output.CrownSignedHeight, sens, -maxHeight, maxHeight);
                    bool flip = signedHeight < 0.0;
                    double absHeight = System.Math.Abs(signedHeight);

                    double newVal = p.CrownMode == CrownMode.Proportional
                        ? System.Math.Round(System.Math.Clamp(absHeight / _crownDragMidChord, 0.0, 0.50), 3)
                        : System.Math.Round(System.Math.Clamp(absHeight, 0.0, 50.0), sens < 0.5 ? 3 : 2);

                    def.Parameters = p with
                    {
                        Crown = newVal,
                        FlipCrown = flip
                    };
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.CustomAngleS1Start:
            case BlendHandleId.CustomAngleS1End:
            case BlendHandleId.CustomAngleS2Start:
            case BlendHandleId.CustomAngleS2End:
            {
                Plane pTan = new(_angleDragAnchor.Origin, _angleDragAnchor.BaseDir, _angleDragAnchor.BaseOrthoDir);
                if (TryIntersectRayPlane(mouseRay, pTan, out Point3d hitPt))
                {
                    Vector3d v = hitPt - _angleDragAnchor.Origin;
                    double cursorDeg = System.Math.Atan2(
                        Vector3d.Multiply(v, _angleDragAnchor.BaseOrthoDir),
                        Vector3d.Multiply(v, _angleDragAnchor.BaseDir)) * (180.0 / System.Math.PI);
                    double rawAngle = AdvanceScaledScalar(cursorDeg, _angleDragAnchor.AngleOffsetDeg, sens, -75.0, 75.0, isAngleDeg: true);
                    double step = shiftHeld ? 5.0 : (sens < 0.5 ? 0.1 : 0.5);
                    double snapped = System.Math.Clamp(System.Math.Round(rawAngle / step) * step, -75.0, 75.0);

                    def.Parameters = _draggingHandle switch
                    {
                        BlendHandleId.CustomAngleS1Start => p with { CustomSide1StartAngleDeg = snapped },
                        BlendHandleId.CustomAngleS1End => p with { CustomSide1EndAngleDeg = snapped },
                        BlendHandleId.CustomAngleS2Start => p with { CustomSide2StartAngleDeg = snapped },
                        _ => p with { CustomSide2EndAngleDeg = snapped }
                    };
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.CustomScaleS1Start:
            case BlendHandleId.CustomScaleS1Mid:
            case BlendHandleId.CustomScaleS1End:
            case BlendHandleId.CustomScaleS2Start:
            case BlendHandleId.CustomScaleS2Mid:
            case BlendHandleId.CustomScaleS2End:
            {
                if (TryComputeAxisDragDistance(mouseRay, _stationDragOrigin, _stationDragAxis, out double dist))
                {
                    double minLen = _stationDragBaseLen1 * 0.15;
                    double maxLen = _stationDragBaseLen1 * 3.00;
                    double effLen = AdvanceScaledScalar(dist, _stationDragBaseLen1, sens, minLen, maxLen);
                    int decimals = sens < 0.5 ? 3 : 2;
                    double newScale = System.Math.Round(System.Math.Clamp(effLen / _stationDragBaseLen1, 0.15, 3.00), decimals);
                    bool lockBoth = p.CustomLockSideScales;

                    if (lockBoth && shiftHeld)
                    {
                        def.Parameters = p with
                        {
                            CustomSide1StartScale = newScale,
                            CustomSide1MidScale = newScale,
                            CustomSide1EndScale = newScale,
                            CustomSide2StartScale = newScale,
                            CustomSide2MidScale = newScale,
                            CustomSide2EndScale = newScale
                        };
                    }
                    else if (lockBoth)
                    {
                        def.Parameters = _draggingHandle switch
                        {
                            BlendHandleId.CustomScaleS1Start or BlendHandleId.CustomScaleS2Start =>
                                p with { CustomSide1StartScale = newScale, CustomSide2StartScale = newScale },
                            BlendHandleId.CustomScaleS1Mid or BlendHandleId.CustomScaleS2Mid =>
                                p with { CustomSide1MidScale = newScale, CustomSide2MidScale = newScale },
                            _ =>
                                p with { CustomSide1EndScale = newScale, CustomSide2EndScale = newScale }
                        };
                    }
                    else
                    {
                        def.Parameters = _draggingHandle switch
                        {
                            BlendHandleId.CustomScaleS1Start => shiftHeld
                                ? p with { CustomSide1StartScale = newScale, CustomSide1MidScale = newScale, CustomSide1EndScale = newScale }
                                : p with { CustomSide1StartScale = newScale },
                            BlendHandleId.CustomScaleS1Mid => shiftHeld
                                ? p with { CustomSide1StartScale = newScale, CustomSide1MidScale = newScale, CustomSide1EndScale = newScale }
                                : p with { CustomSide1MidScale = newScale },
                            BlendHandleId.CustomScaleS1End => shiftHeld
                                ? p with { CustomSide1StartScale = newScale, CustomSide1MidScale = newScale, CustomSide1EndScale = newScale }
                                : p with { CustomSide1EndScale = newScale },
                            BlendHandleId.CustomScaleS2Start => shiftHeld
                                ? p with { CustomSide2StartScale = newScale, CustomSide2MidScale = newScale, CustomSide2EndScale = newScale }
                                : p with { CustomSide2StartScale = newScale },
                            BlendHandleId.CustomScaleS2Mid => shiftHeld
                                ? p with { CustomSide2StartScale = newScale, CustomSide2MidScale = newScale, CustomSide2EndScale = newScale }
                                : p with { CustomSide2MidScale = newScale },
                            _ => shiftHeld
                                ? p with { CustomSide2StartScale = newScale, CustomSide2MidScale = newScale, CustomSide2EndScale = newScale }
                                : p with { CustomSide2EndScale = newScale }
                        };
                    }
                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.CustomCvAxisV:
            case BlendHandleId.CustomCvAxisU:
            case BlendHandleId.CustomCvAxisN:
            {
                if (_cvDragItems.Count == 0 || _cvDragU < 0 || _cvDragV <= 0)
                    break;

                if (!TryComputeSignedAxisProjection(mouseRay, _cvDragStartPos, _cvDragAxis, out double proj))
                    break;

                double deltaAlongAxis = AdvanceScaledScalar(proj, 0.0, sens);
                var offsets = p.CustomCvOffsets is { Count: > 0 }
                    ? new List<CvOffsetEntry>(p.CustomCvOffsets)
                    : new List<CvOffsetEntry>();

                foreach (var item in _cvDragItems)
                {
                    if (_draggingHandle == BlendHandleId.CustomCvAxisN && item.NormalLocked)
                        continue;

                    Point3d targetPos = item.StartPos + item.LocalAxis * deltaAlongAxis;
                    Vector3d delta = targetPos - item.BasePos;
                    double dCross = Vector3d.Multiply(delta, item.Cross);
                    double dEdge = Vector3d.Multiply(delta, item.Edge);
                    double dNorm = item.NormalLocked ? 0.0 : Vector3d.Multiply(delta, item.Normal);

                    int existingIdx = offsets.FindIndex(o => o.UIndex == item.U && o.VIndex == item.V);
                    var updated = new CvOffsetEntry(item.U, item.V, dCross, dEdge, dNorm);
                    if (existingIdx >= 0) offsets[existingIdx] = updated;
                    else offsets.Add(updated);
                }

                var surf = output.SolveResult.Surface;
                def.Parameters = p with
                {
                    CustomCvGridUCount = surf.UCount,
                    CustomCvGridVCount = surf.VCount,
                    CustomCvOffsets = offsets
                };
                NotifyDragEdit(def);
                break;
            }
            case BlendHandleId.ShortPathS1Start:
            case BlendHandleId.ShortPathS1End:
            case BlendHandleId.ShortPathS2Start:
            case BlendHandleId.ShortPathS2End:
            {
                if (_shortPathDragCtx is null)
                    break;

                bool isSide1 = _draggingHandle is BlendHandleId.ShortPathS1Start or BlendHandleId.ShortPathS1End;
                bool isEnd = _draggingHandle is BlendHandleId.ShortPathS1End or BlendHandleId.ShortPathS2End;
                var segList = isSide1 ? def.Side1Segments : def.Side2Segments;
                if (segList.Count != 1 || !segList[0].IsDraggableCos)
                    break;

                var seg = segList[0];
                if (!seg.IsShortPathCos && !seg.HasCosWarpEndpoints && (!_shortPathDragStartNorm.IsValid || !_shortPathDragEndNorm.IsValid))
                    break;

                if (_shortPathDragCtx.TryProjectRayWithSnap(
                        viewport, screenX, screenY, mouseRay,
                        out Point3d hitPt, out double normU, out double normV, out CurveOsnapHit? osnapHit))
                {
                    double minSep = System.Math.Max(_doc.ModelAbsoluteTolerance * 5.0, 1e-3);
                    if (_shortPathOppositePt.IsValid && hitPt.DistanceTo(_shortPathOppositePt) <= minSep)
                        break;

                    _conduit.ActiveOsnapHit = osnapHit;
                    BoundarySegmentRef baseSeg = seg.IsShortPathCos || seg.HasCosWarpEndpoints
                        ? seg
                        : seg with
                        {
                            ShortPathStartU = _shortPathDragStartNorm.X,
                            ShortPathStartV = _shortPathDragStartNorm.Y,
                            ShortPathEndU = _shortPathDragEndNorm.X,
                            ShortPathEndV = _shortPathDragEndNorm.Y
                        };
                    var updatedSeg = isEnd
                        ? baseSeg with { ShortPathEndU = normU, ShortPathEndV = normV }
                        : baseSeg with { ShortPathStartU = normU, ShortPathStartV = normV };

                    if (isSide1)
                        def.Side1Segments = new List<BoundarySegmentRef> { updatedSeg };
                    else
                        def.Side2Segments = new List<BoundarySegmentRef> { updatedSeg };

                    NotifyDragEdit(def);
                }
                break;
            }
            case BlendHandleId.ShortPathS1Mid:
            case BlendHandleId.ShortPathS2Mid:
            {
                if (_shortPathDragCtx is null || !_shortPathBaseMidNorm.IsValid)
                    break;

                bool isSide1 = _draggingHandle == BlendHandleId.ShortPathS1Mid;
                var segList = isSide1 ? def.Side1Segments : def.Side2Segments;
                if (segList.Count != 1 || !segList[0].IsDraggableCos)
                    break;

                var seg = segList[0];

                // Gentle snap back to the unbowed base curve midpoint within 8px (bypassed while holding Alt).
                if (!CurveDragOsnapHelper.IsAltKeyDown() && _shortPathBaseMidPt.IsValid && IsWorldPointInFrontOfCamera(viewport, _shortPathBaseMidPt))
                {
                    Point2d cBase = viewport.WorldToClient(_shortPathBaseMidPt);
                    if (cBase.IsValid && Dist2D(cBase.X - screenX, cBase.Y - screenY) <= 8.0)
                    {
                        string snapLabel = seg.IsShortPathCos ? "Geodesic" : "Original";
                        _conduit.ActiveOsnapHit = new CurveOsnapHit(OsnapModes.Midpoint, 0.5, _shortPathBaseMidPt, snapLabel);
                        var resetSeg = seg with { ShortPathMidAlong = double.NaN, ShortPathMidAcross = double.NaN };
                        if (isSide1)
                            def.Side1Segments = new List<BoundarySegmentRef> { resetSeg };
                        else
                            def.Side2Segments = new List<BoundarySegmentRef> { resetSeg };
                        NotifyDragEdit(def);
                        break;
                    }
                }

                if (_shortPathDragCtx.TryProjectRayWithSnap(
                        viewport, screenX, screenY, mouseRay,
                        out _, out double normU, out double normV, out CurveOsnapHit? osnapHit))
                {
                    bool hasStoredEnds = seg.IsShortPathCos || seg.HasCosWarpEndpoints;
                    Point2d sNorm = hasStoredEnds ? new Point2d(seg.ShortPathStartU, seg.ShortPathStartV) : _shortPathDragStartNorm;
                    Point2d eNorm = hasStoredEnds ? new Point2d(seg.ShortPathEndU, seg.ShortPathEndV) : _shortPathDragEndNorm;
                    if (sNorm.IsValid && eNorm.IsValid &&
                        ShortPathCosResolver.TryComputeRelativeMidOffset(
                            sNorm, eNorm, _shortPathBaseMidNorm, new Point2d(normU, normV),
                            out double midAlong, out double midAcross))
                    {
                        _conduit.ActiveOsnapHit = osnapHit;
                        var updatedSeg = seg with { ShortPathMidAlong = midAlong, ShortPathMidAcross = midAcross };
                        if (isSide1)
                            def.Side1Segments = new List<BoundarySegmentRef> { updatedSeg };
                        else
                            def.Side2Segments = new List<BoundarySegmentRef> { updatedSeg };
                        NotifyDragEdit(def);
                    }
                }
                break;
            }
        }
    }

    private static bool IsWorldPointInFrontOfCamera(RhinoViewport viewport, Point3d worldPt)
    {
        if (!worldPt.IsValid)
            return false;
        if (!viewport.IsPerspectiveProjection)
            return true;
        return Vector3d.Multiply(worldPt - viewport.CameraLocation, viewport.CameraDirection) > 0.0;
    }

    private static bool IsShortPathHandle(BlendHandleId id) =>
        id is BlendHandleId.ShortPathS1Start or BlendHandleId.ShortPathS1End or BlendHandleId.ShortPathS1Mid
            or BlendHandleId.ShortPathS2Start or BlendHandleId.ShortPathS2End or BlendHandleId.ShortPathS2Mid;

    public void Dispose()
    {
        _shortPathDragCtx?.Dispose();
        _shortPathDragCtx = null;
        _shortPathOppositePt = Point3d.Unset;
        _shortPathBaseMidPt = Point3d.Unset;
        _shortPathBaseMidNorm = Point2d.Unset;
        _osnap.Clear();
    }

    private static void AddLineConnectedCvs(
        HashSet<(int U, int V)> selected,
        int u0, int v0,
        int u1, int v1,
        int uCount, int maxEditableV)
    {
        int du = System.Math.Abs(u1 - u0);
        int dv = System.Math.Abs(v1 - v0);
        int su = u0 < u1 ? 1 : -1;
        int sv = v0 < v1 ? 1 : -1;
        int err = du - dv;

        int u = u0;
        int v = v0;
        while (true)
        {
            if (u >= 0 && u < uCount && v >= 1 && v <= maxEditableV)
                selected.Add((u, v));
            if (u == u1 && v == v1)
                break;

            int e2 = 2 * err;
            if (e2 > -dv)
            {
                err -= dv;
                u += su;
            }
            if (e2 < du)
            {
                err += du;
                v += sv;
            }
        }
    }

    private static EdgeAlignMode CycleFlowMode(EdgeAlignMode current) => current switch
    {
        EdgeAlignMode.Default => EdgeAlignMode.Edge,
        EdgeAlignMode.Edge => EdgeAlignMode.ConnectEnds,
        EdgeAlignMode.ConnectEnds => EdgeAlignMode.Extend,
        EdgeAlignMode.Extend => EdgeAlignMode.Perpendicular,
        _ => EdgeAlignMode.Default
    };

    private static bool IsCustomCvAxisHandle(BlendHandleId id) =>
        id is BlendHandleId.CustomCvAxisV or BlendHandleId.CustomCvAxisU or BlendHandleId.CustomCvAxisN;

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

    private static bool IsCustomAngleHandle(BlendHandleId id) =>
        id is BlendHandleId.CustomAngleS1Start or BlendHandleId.CustomAngleS1End
            or BlendHandleId.CustomAngleS2Start or BlendHandleId.CustomAngleS2End;

    private static bool IsCustomScaleHandle(BlendHandleId id) =>
        id is BlendHandleId.CustomScaleS1Start or BlendHandleId.CustomScaleS1Mid or BlendHandleId.CustomScaleS1End
            or BlendHandleId.CustomScaleS2Start or BlendHandleId.CustomScaleS2Mid or BlendHandleId.CustomScaleS2End;

    private static bool TryIntersectRayPlane(Line mouseRay, Plane plane, out Point3d hitPt)
    {
        hitPt = Point3d.Unset;
        Vector3d dir = mouseRay.Direction;
        if (!dir.Unitize() || System.Math.Abs(Vector3d.Multiply(dir, plane.Normal)) < 0.04)
            return false;
        if (!Intersection.LinePlane(mouseRay, plane, out double t))
            return false;
        hitPt = mouseRay.PointAt(t);
        return hitPt.IsValid;
    }

    private static double WrapSignedDegrees(double deg)
    {
        double a = (deg + 180.0) % 360.0;
        if (a < 0.0) a += 360.0;
        return a - 180.0;
    }

    private static bool TryComputeSignedAxisProjection(Line mouseRay, Point3d origin, Vector3d unitAxis, out double projection)
    {
        projection = 0.0;
        Vector3d rayDir = mouseRay.Direction;
        Vector3d axisDir = unitAxis;
        // Guard against near-parallel camera ray looking straight down the handle axis.
        if (!rayDir.Unitize() || !axisDir.Unitize() || System.Math.Abs(Vector3d.Multiply(rayDir, axisDir)) > 0.985)
            return false;

        Line axisLine = new(origin, origin + axisDir);
        if (!Intersection.LineLine(axisLine, mouseRay, out double tAxis, out _, tolerance: 0.0, finiteSegments: false))
            return false;

        projection = tAxis;
        return true;
    }

    private static bool TryComputeAxisDragDistance(Line mouseRay, Point3d origin, Vector3d unitAxis, out double dist)
    {
        return TryComputeSignedAxisProjection(mouseRay, origin, unitAxis, out dist);
    }

    private static double ComputeInverseFormFactor(double draggedBoundaryLen, double refLenAt1)
    {
        if (draggedBoundaryLen <= 1e-5)
            return 1.0;

        // Clamp dragged distance to sensible range around refLenAt1 so grazing rays never jump violently.
        double clampedLen = System.Math.Clamp(draggedBoundaryLen, refLenAt1 * 0.45, refLenAt1 * 2.2);
        double ratio = refLenAt1 / clampedLen;
        double ff = (ratio - 0.55) / 0.45;
        return System.Math.Round(System.Math.Clamp(ff, 0.10, 2.00), 2);
    }

    private static bool TryComputeAxisDragFactor(Line mouseRay, Point3d origin, Vector3d axis, double baseLength, out double factor)
    {
        factor = 1.0;
        if (baseLength <= 1e-8)
            return false;

        Vector3d rayDir = mouseRay.Direction;
        Vector3d axisDir = axis;
        // Guard against near-parallel camera ray looking straight down the handle axis.
        if (!rayDir.Unitize() || !axisDir.Unitize() || System.Math.Abs(Vector3d.Multiply(rayDir, axisDir)) > 0.985)
            return false;

        Line handleLine = new(origin, origin + axisDir * baseLength);
        if (!Intersection.LineLine(handleLine, mouseRay, out double tHandle, out _, tolerance: 0.0, finiteSegments: false))
            return false;

        // Return raw unclamped/unrounded factor so AdvanceScaledScalar integrates fine Ctrl motion cleanly.
        factor = tHandle;
        return true;
    }

    private static bool TryProjectRayToCurveFraction(Line mouseRay, Curve? curve, bool byLength, out double fraction)
    {
        fraction = 0.0;
        if (curve is null)
            return false;

        const int steps = 80;
        double bestDistSq = double.MaxValue;
        double bestFrac = 0.0;

        Point3d EvalAt(double f)
        {
            if (byLength && curve.NormalizedLengthParameter(f, out double tl))
                return curve.PointAt(tl);
            return curve.PointAt(curve.Domain.ParameterAt(f));
        }

        for (int i = 0; i <= steps; i++)
        {
            double f = (double)i / steps;
            Point3d pt = EvalAt(f);
            Point3d closestOnRay = mouseRay.ClosestPoint(pt, limitToFiniteSegment: false);
            double distSq = pt.DistanceToSquared(closestOnRay);
            if (distSq < bestDistSq)
            {
                bestDistSq = distSq;
                bestFrac = f;
            }
        }

        double lo = System.Math.Max(0.0, bestFrac - 1.0 / steps);
        double hi = System.Math.Min(1.0, bestFrac + 1.0 / steps);
        for (int i = 0; i <= 20; i++)
        {
            double f = lo + (hi - lo) * i / 20.0;
            Point3d pt = EvalAt(f);
            Point3d closestOnRay = mouseRay.ClosestPoint(pt, limitToFiniteSegment: false);
            double distSq = pt.DistanceToSquared(closestOnRay);
            if (distSq < bestDistSq)
            {
                bestDistSq = distSq;
                bestFrac = f;
            }
        }

        fraction = bestFrac;
        return true;
    }
}
