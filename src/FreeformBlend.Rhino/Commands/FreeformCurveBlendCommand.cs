using System;
using System.Drawing;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Commands;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Commands;

/// <summary>
/// Creates an Alias-style Freeform Curve Blend between two curves, surface edges,
/// trimmed edges / curves-on-surface, or surface isoparms with G0-G3 continuity,
/// Curve Flow / Perpendicular / Surface Flow / Connect alignment, Planar, Closest Point,
/// Form Factor / Shape control, Rebuild, and live construction history.
/// </summary>
public sealed class FreeformCurveBlendCommand : Command
{
    public static FreeformCurveBlendCommand? Instance { get; private set; }
    private int _lastIsoDirection;

    public FreeformCurveBlendCommand()
    {
        Instance = this;
    }

    public override string EnglishName => "FreeformCurveBlend";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        BlendHistoryManager.TryReplayCurveHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (CurveBlendSession.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        var draftDef = new CurveBlendDefinition
        {
            Parameters = new CurveBlendParameters
            {
                Side1Continuity = ContinuityOrder.G2,
                Side2Continuity = ContinuityOrder.G2,
                Side1Alignment = CurveAlignMode.CurveFlow,
                Side2Alignment = CurveAlignMode.CurveFlow,
                BlendControl = CurveBlendControlMode.Shape,
                LockShapeControls = true
            },
            CreateMetadata = true,
            CreateHistory = true
        };
        FreeformBlendPlugin.Instance?.ApplyCurveUserPreferences(draftDef, assumeSurfaceCapable: true);

        var dialog = new FreeformCurveBlendDialog(draftDef, isEditMode: false);
        dialog.SetPreSelectionMode(true, "Step 1/2: Select Side 1 curve, edge, or Isoparm");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(CurveBlendDefinition updated) => draftDef = updated;
        void OnSliderDragging(CurveBlendDefinition updated) => draftDef = updated;
        void OnResetDefaults()
        {
            draftDef = new CurveBlendDefinition();
            dialog.SyncFromDefinition(draftDef);
            dialog.UpdateAnchorCapabilities(side1HasSurface: true, side2HasSurface: true, supportsRebuild: true);
        }
        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParametersChanged -= OnParamsChanged;
            dialog.SliderDragging -= OnSliderDragging;
            dialog.ResetDefaultsRequested -= OnResetDefaults;
            dialog.CancelRequested -= OnCancel;
        }

        dialog.ParametersChanged += OnParamsChanged;
        dialog.SliderDragging += OnSliderDragging;
        dialog.ResetDefaultsRequested += OnResetDefaults;
        dialog.CancelRequested += OnCancel;

        try
        {
            CurveAnchorRef side1Anchor;
            CurveAnchorRef side2Anchor;

            using (var previewConduit = new CurvePickPreviewConduit { Enabled = true })
            {
                try
                {
                    if (!TryPickCurveAnchor(doc, "Side 1", isSide1: true, ref _lastIsoDirection, out side1Anchor)
                        || host.CancelledByDialog)
                    {
                        return Result.Cancel;
                    }

                    previewConduit.SetSide1Preview(doc, side1Anchor);
                    doc.Views.Redraw();
                    dialog.SetPreSelectionPrompt("Step 2/2: Select Side 2 curve, edge, or Isoparm");

                    if (!TryPickCurveAnchor(doc, "Side 2", isSide1: false, ref _lastIsoDirection, out side2Anchor)
                        || host.CancelledByDialog)
                    {
                        return Result.Cancel;
                    }
                }
                finally
                {
                    previewConduit.Enabled = false;
                    doc.Objects.UnselectAll();
                    doc.Views.Redraw();
                }
            }

            if (RhinoCurveEndpointSampler.TryEvaluateAnchorPoint(doc, side1Anchor, out Point3d p1) &&
                RhinoCurveEndpointSampler.TryEvaluateAnchorPoint(doc, side2Anchor, out Point3d p2))
            {
                double tol = System.Math.Max(doc.ModelAbsoluteTolerance * 2.0, 1e-6);
                if (p1.DistanceTo(p2) <= tol)
                {
                    RhinoApp.WriteLine("FreeformCurveBlend: Side 1 and Side 2 blend points coincide; pick two distinct locations.");
                    return Result.Cancel;
                }
            }

            var definition = dialog.GetCurrentDefinitionSnapshot();
            definition.Side1Anchor = side1Anchor;
            definition.Side2Anchor = side2Anchor;

            var p = definition.Parameters;
            definition.Parameters = p with
            {
                Side1Alignment = !side1Anchor.HasSurface && p.Side1Alignment == CurveAlignMode.SurfaceFlow
                    ? CurveAlignMode.CurveFlow
                    : p.Side1Alignment,
                Side2Alignment = !side2Anchor.HasSurface && p.Side2Alignment == CurveAlignMode.SurfaceFlow
                    ? CurveAlignMode.CurveFlow
                    : p.Side2Alignment,
                Rebuild = definition.SupportsRebuild && p.Rebuild
            };

            DetachHandlers();
            host.MarkHandedOff();
            CurveBlendSession.Start(doc, definition, existingDialog: dialog);
            return Result.Success;
        }
        finally
        {
            DetachHandlers();
        }
    }

    private static bool TryPickCurveAnchor(
        RhinoDoc doc,
        string sideLabel,
        bool isSide1,
        ref int lastIsoDirection,
        out CurveAnchorRef anchor)
    {
        anchor = default;

        while (true)
        {
            using var go = new GetObject();
            go.SetCommandPrompt($"Select {sideLabel} curve or surface edge");
            go.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;
            int optIsoIdx = go.AddOption("Isoparm");

            GetResult res = go.Get();
            if (res == GetResult.Option)
            {
                if (go.OptionIndex() == optIsoIdx)
                {
                    if (TryPickSurfaceIsoparm(doc, sideLabel, isSide1, ref lastIsoDirection, out anchor))
                        return true;
                }
                continue;
            }

            if (res != GetResult.Object || go.ObjectCount == 0)
                return false;

            ObjRef objRef = go.Object(0);
            doc.Objects.UnselectAll();

            if (TryExtractPickedCurveOrEdgeAnchor(objRef, out anchor))
                return true;

            RhinoApp.WriteLine($"FreeformCurveBlend: Selected {sideLabel} object is not a valid curve or surface edge.");
        }
    }

    private static bool TryExtractPickedCurveOrEdgeAnchor(ObjRef objRef, out CurveAnchorRef anchor)
    {
        anchor = default;
        if (objRef.ObjectId == Guid.Empty)
            return false;

        Point3d pickPt = objRef.SelectionPoint();
        BrepEdge? edge = objRef.Edge();
        if (edge is not null)
        {
            Brep? brep = objRef.Brep() ?? edge.Brep;
            bool ownsBrep = false;
            if (brep is null &&
                RhinoEdgeSampler.TryResolveBrep(objRef.Object()?.Geometry, out Brep? resolvedBrep, out ownsBrep))
            {
                brep = resolvedBrep;
            }

            try
            {
                int edgeIdx = edge.EdgeIndex;
                int faceIdx = -1;
                bool isTrimmedOrCos = false;
                double tFrac = 0.5;

                if (brep is not null && edgeIdx >= 0 && edgeIdx < brep.Edges.Count)
                {
                    BrepEdge resolvedEdge = brep.Edges[edgeIdx];
                    BrepTrim? trim = RhinoEdgeSampler.ResolveTrim(brep, resolvedEdge, -1);
                    if (trim is not null)
                    {
                        faceIdx = trim.Face?.FaceIndex ?? -1;
                        isTrimmedOrCos = trim.IsoStatus == IsoStatus.None;
                    }

                    if (pickPt.IsValid &&
                        RhinoCurveEndpointSampler.TryComputeClosestPointFraction(resolvedEdge, pickPt, out double frac))
                    {
                        tFrac = frac;
                    }
                }
                else if (pickPt.IsValid &&
                         RhinoCurveEndpointSampler.TryComputeClosestPointFraction(edge, pickPt, out double edgeFrac))
                {
                    tFrac = edgeFrac;
                }

                anchor = CurveAnchorRef.ForSurfaceEdge(
                    objRef.ObjectId,
                    edgeIdx,
                    faceIdx,
                    isTrimmedOrCos,
                    curveParamT: tFrac);
                return true;
            }
            finally
            {
                if (ownsBrep)
                    brep?.Dispose();
            }
        }

        Curve? crv = objRef.Curve();
        if (crv is null)
            return false;

        double curveFrac = 0.5;
        if (pickPt.IsValid &&
            RhinoCurveEndpointSampler.TryComputeClosestPointFraction(crv, pickPt, out double computedFrac))
        {
            curveFrac = computedFrac;
        }

        anchor = CurveAnchorRef.ForFreeCurve(objRef.ObjectId, curveParamT: curveFrac);
        return true;
    }

    private static bool TryPickSurfaceIsoparm(
        RhinoDoc doc,
        string sideLabel,
        bool isSide1,
        ref int lastIsoDirection,
        out CurveAnchorRef anchor)
    {
        anchor = default;

        using var goFace = new GetObject();
        goFace.SetCommandPrompt($"Select {sideLabel} surface for isoparm");
        goFace.GeometryFilter = ObjectType.Surface;
        goFace.SubObjectSelect = true;
        goFace.EnablePreSelect(false, true);
        goFace.DeselectAllBeforePostSelect = true;

        GetResult faceRes = goFace.Get();
        if (faceRes != GetResult.Object || goFace.ObjectCount == 0)
            return false;

        ObjRef faceObjRef = goFace.Object(0);
        Guid parentId = faceObjRef.ObjectId;
        doc.Objects.UnselectAll();

        BrepFace? pickedFace = faceObjRef.Face();
        Brep? tempBrep = null;
        bool ownsTempBrep = false;
        int faceIndex = pickedFace?.FaceIndex ?? 0;

        try
        {
            if (pickedFace is null)
            {
                if (RhinoEdgeSampler.TryResolveBrep(faceObjRef.Object()?.Geometry, out tempBrep, out ownsTempBrep) &&
                    tempBrep is not null && tempBrep.Faces.Count > 0)
                {
                    faceIndex = System.Math.Clamp(faceObjRef.GeometryComponentIndex.Index, 0, tempBrep.Faces.Count - 1);
                    pickedFace = tempBrep.Faces[faceIndex];
                }
            }

            if (pickedFace is null)
            {
                RhinoApp.WriteLine("FreeformCurveBlend: Could not resolve a surface face for isoparm selection.");
                return false;
            }

            using var gp = new IsoparmGetPoint(pickedFace, isSide1)
            {
                IsoDirection = lastIsoDirection == 1 ? 1 : 0
            };
            gp.SetCommandPrompt($"Pick {sideLabel} isoparm point on surface");
            gp.Constrain(pickedFace, allowPickingPointOffObject: false);

            var dirToggle = new OptionToggle(gp.IsoDirection == 1, "U", "V");
            gp.AddOptionToggle("Direction", ref dirToggle);

            while (true)
            {
                GetResult ptRes = gp.Get();
                if (ptRes == GetResult.Option)
                {
                    gp.IsoDirection = dirToggle.CurrentValue ? 1 : 0;
                    lastIsoDirection = gp.IsoDirection;
                    continue;
                }

                if (ptRes != GetResult.Point)
                    return false;

                Point3d pt = gp.Point();
                if (!pickedFace.ClosestPoint(pt, out double u, out double v))
                    return false;

                int isoDir = gp.IsoDirection == 1 ? 1 : 0;
                lastIsoDirection = isoDir;

                double constParam = isoDir == 0 ? v : u;
                double isoParamFrac = RhinoCurveEndpointSampler.ParameterToNormalizedFraction(
                    pickedFace.Domain(1 - isoDir), constParam);

                double curveParamT;
                using (Curve? isoCrv = pickedFace.IsoCurve(isoDir, constParam))
                {
                    if (isoCrv is not null &&
                        RhinoCurveEndpointSampler.TryComputeClosestPointFraction(isoCrv, pt, out double tFrac))
                    {
                        curveParamT = tFrac;
                    }
                    else
                    {
                        curveParamT = RhinoCurveEndpointSampler.ParameterToNormalizedFraction(
                            pickedFace.Domain(isoDir), isoDir == 0 ? u : v);
                    }
                }

                anchor = CurveAnchorRef.ForSurfaceIsoparm(
                    parentId,
                    faceIndex,
                    isoDir,
                    isoParamFrac,
                    curveParamT);
                return true;
            }
        }
        finally
        {
            if (ownsTempBrep)
                tempBrep?.Dispose();
        }
    }

    private sealed class IsoparmGetPoint : GetPoint
    {
        private readonly BrepFace _face;
        private readonly System.Drawing.Color _previewColor;

        public int IsoDirection { get; set; }

        public IsoparmGetPoint(BrepFace face, bool isSide1)
        {
            _face = face;
            _previewColor = isSide1
                ? System.Drawing.Color.FromArgb(80, 235, 220)
                : System.Drawing.Color.FromArgb(245, 230, 70);
        }

        protected override void OnDynamicDraw(GetPointDrawEventArgs e)
        {
            base.OnDynamicDraw(e);

            if (!_face.ClosestPoint(e.CurrentPoint, out double u, out double v))
                return;

            int isoDir = IsoDirection == 1 ? 1 : 0;
            double constParam = isoDir == 0 ? v : u;
            using Curve? isoCurve = _face.IsoCurve(isoDir, constParam);
            if (isoCurve is not null)
                e.Display.DrawCurve(isoCurve, _previewColor, 3);

            e.Display.DrawPoint(e.CurrentPoint, PointStyle.RoundControlPoint, 7, System.Drawing.Color.FromArgb(45, 130, 255));
        }
    }

    private sealed class CurvePickPreviewConduit : DisplayConduit, IDisposable
    {
        private Curve? _side1Curve;
        private Point3d _side1Point = Point3d.Unset;

        public void SetSide1Preview(RhinoDoc doc, CurveAnchorRef anchor)
        {
            _side1Curve?.Dispose();
            _side1Curve = null;
            _side1Point = Point3d.Unset;

            if (RhinoCurveEndpointSampler.TryResolveCurveForSampling(doc, anchor, out Curve? crv) && crv is not null)
            {
                _side1Curve = crv;
                double t = RhinoCurveEndpointSampler.NormalizedFractionToParameter(crv.Domain, anchor.CurveParamT);
                _side1Point = crv.PointAt(t);
            }
        }

        protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
        {
            base.CalculateBoundingBox(e);
            if (_side1Curve is not null)
                e.IncludeBoundingBox(_side1Curve.GetBoundingBox(false));
            if (_side1Point.IsValid)
                e.IncludeBoundingBox(new BoundingBox(_side1Point, _side1Point));
        }

        protected override void DrawOverlay(DrawEventArgs e)
        {
            if (_side1Curve is not null)
                e.Display.DrawCurve(_side1Curve, Color.FromArgb(80, 235, 220), 3);
            if (_side1Point.IsValid)
                e.Display.DrawPoint(_side1Point, PointStyle.RoundControlPoint, 7, Color.FromArgb(45, 130, 255));
        }

        public void Dispose()
        {
            Enabled = false;
            _side1Curve?.Dispose();
            _side1Curve = null;
        }
    }
}
