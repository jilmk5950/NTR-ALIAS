using System;
using System.Drawing;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Math;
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
/// Creates an Alias 2026.1-style Freeform Curve Fillet between two picked curves or surface edges / COS:
/// - Clean two-step picking: Curve/Edge 1 (Pink preview) then Curve/Edge 2 (Yellow preview)
/// - Records normalized pick parameters (quadrant dots) and launches <see cref="CurveFilletEditSession"/>
/// - Supports G0 Chamfer, G1 Circular (degree-5 non-rational Bezier), G1 Tangent, G2/G3 Curvature,
///   Radius/Chord construction, Specify fillet plane, non-destructive per-side trimming, and History.
/// </summary>
public sealed class FreeformCurveFilletCommand : Command
{
    public static FreeformCurveFilletCommand? Instance { get; private set; }

    public FreeformCurveFilletCommand()
    {
        Instance = this;
        CurveFilletHistoryHandler.CurveFilletCommandInstance = this;
    }

    public override string EnglishName => "FreeformCurveFillet";

    protected override bool ReplayHistory(ReplayHistoryData replay) =>
        CurveFilletHistoryHandler.TryReplayCurveFilletHistory(replay);

    protected override Result RunCommand(RhinoDoc doc, RunMode mode)
    {
        if (ViewportInputGuard.WasJustConfirmedByViewportKey())
            return Result.Cancel;

        ActiveSessionManager.CancelActiveSession();

        var parameters = new CurveFilletParameters();
        if (AlignVectorHelper.TryCaptureActiveViewDirection(doc, out Vec3 viewDir))
        {
            parameters = parameters with
            {
                PlaneVector = parameters.PlaneVector with { SavedViewDirection = viewDir }
            };
        }

        var draftDef = new CurveFilletDefinition
        {
            Parameters = parameters,
            TrimSide1 = false,
            TrimSide2 = false,
            AutoUpdateHistory = true
        };
        FreeformBlendPlugin.Instance?.ApplyCurveFilletUserPreferences(draftDef, allowTrimWhenUnpicked: true);

        var dialog = new FreeformCurveFilletDialog(draftDef, isEditMode: false);
        dialog.SetPreSelectionMode(true, "Step 1/2: Select first curve or edge (Pink)");

        using var host = new PreSelectionHost(doc, dialog);

        void OnParamsChanged(CurveFilletDefinition updated) => draftDef = updated;
        void OnSliderDragging(CurveFilletDefinition updated) => draftDef = updated;
        void OnRefreshView()
        {
            if (AlignVectorHelper.TryCaptureActiveViewDirection(doc, out Vec3 v))
            {
                draftDef.Parameters = draftDef.Parameters with
                {
                    PlaneVector = draftDef.Parameters.PlaneVector with { SavedViewDirection = v }
                };
                dialog.SyncFromDefinition(draftDef, new Vector3d(v.X, v.Y, v.Z));
            }
        }
        void OnReset()
        {
            draftDef = new CurveFilletDefinition();
            dialog.SyncFromDefinition(draftDef);
        }
        void OnCancel() => host.RequestCancel();

        void DetachHandlers()
        {
            dialog.ParametersChanged -= OnParamsChanged;
            dialog.SliderDragging -= OnSliderDragging;
            dialog.RefreshViewVectorRequested -= OnRefreshView;
            dialog.ResetRequested -= OnReset;
            dialog.CancelRequested -= OnCancel;
        }

        dialog.ParametersChanged += OnParamsChanged;
        dialog.SliderDragging += OnSliderDragging;
        dialog.RefreshViewVectorRequested += OnRefreshView;
        dialog.ResetRequested += OnReset;
        dialog.CancelRequested += OnCancel;

        try
        {
            CurveAnchorRef side1Anchor;
            CurveAnchorRef side2Anchor;

            using (var previewConduit = new CurveFilletPickPreviewConduit { Enabled = true })
            {
                try
                {
                    if (!TryPickCurveOrEdge(doc, "Select first curve or surface edge (Pink) for Curve Fillet", out side1Anchor)
                        || host.CancelledByDialog)
                    {
                        return Result.Cancel;
                    }

                    previewConduit.SetSide1Preview(doc, side1Anchor);
                    doc.Views.Redraw();
                    dialog.SetPreSelectionPrompt("Step 2/2: Select second curve or edge (Yellow)");

                    if (!TryPickCurveOrEdge(doc, "Select second curve or surface edge (Yellow) for Curve Fillet", out side2Anchor)
                        || host.CancelledByDialog)
                    {
                        return Result.Cancel;
                    }

                    if (side1Anchor.ObjectId == side2Anchor.ObjectId &&
                        side1Anchor.Kind == side2Anchor.Kind &&
                        side1Anchor.EdgeIndex == side2Anchor.EdgeIndex)
                    {
                        RhinoApp.WriteLine("FreeformCurveFillet: Please select two distinct curves or surface edges.");
                        return Result.Cancel;
                    }

                    previewConduit.SetSide2Preview(doc, side2Anchor);
                    doc.Views.Redraw();
                }
                finally
                {
                    previewConduit.Enabled = false;
                    doc.Objects.UnselectAll();
                    doc.Views.Redraw();
                }
            }

            var definition = dialog.GetCurrentDefinitionSnapshot();
            definition.Side1Anchor = side1Anchor;
            definition.Side2Anchor = side2Anchor;
            definition.Side1PickParamT = side1Anchor.CurveParamT;
            definition.Side2PickParamT = side2Anchor.CurveParamT;

            // Enforce that trimming is only ever enabled on FreeCurve inputs (never BrepEdge).
            if (!definition.CanTrimSide1)
                definition.TrimSide1 = false;
            if (!definition.CanTrimSide2)
                definition.TrimSide2 = false;

            if (definition.Parameters.PlaneVector.Mode == AlignVectorMode.View &&
                AlignVectorHelper.TryCaptureActiveViewDirection(doc, out Vec3 freshView))
            {
                definition.Parameters = definition.Parameters with
                {
                    PlaneVector = definition.Parameters.PlaneVector with { SavedViewDirection = freshView }
                };
            }

            DetachHandlers();
            host.MarkHandedOff();
            CurveFilletEditSession.Start(doc, definition, existingDialog: dialog);
            return Result.Success;
        }
        finally
        {
            DetachHandlers();
        }
    }

    private static bool TryPickCurveOrEdge(RhinoDoc doc, string prompt, out CurveAnchorRef anchor)
    {
        anchor = default;

        while (true)
        {
            using var go = new GetObject();
            go.SetCommandPrompt(prompt);
            go.GeometryFilter = ObjectType.EdgeFilter | ObjectType.Curve;
            go.SubObjectSelect = true;
            go.EnablePreSelect(false, true);
            go.DeselectAllBeforePostSelect = true;

            GetResult res = go.Get();
            if (res != GetResult.Object || go.ObjectCount == 0)
                return false;

            ObjRef objRef = go.Object(0);
            doc.Objects.UnselectAll();

            if (TryExtractCurveOrEdgeAnchor(objRef, out anchor))
                return true;

            RhinoApp.WriteLine("FreeformCurveFillet: Selected object is not a valid curve or surface edge.");
        }
    }

    private static bool TryExtractCurveOrEdgeAnchor(ObjRef objRef, out CurveAnchorRef anchor)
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

    private sealed class CurveFilletPickPreviewConduit : DisplayConduit, IDisposable
    {
        private static readonly Color PinkColor = Color.FromArgb(255, 110, 195);
        private static readonly Color YellowColor = Color.FromArgb(255, 225, 70);

        private Curve? _side1Curve;
        private Point3d _side1Point = Point3d.Unset;
        private Curve? _side2Curve;
        private Point3d _side2Point = Point3d.Unset;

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

        public void SetSide2Preview(RhinoDoc doc, CurveAnchorRef anchor)
        {
            _side2Curve?.Dispose();
            _side2Curve = null;
            _side2Point = Point3d.Unset;

            if (RhinoCurveEndpointSampler.TryResolveCurveForSampling(doc, anchor, out Curve? crv) && crv is not null)
            {
                _side2Curve = crv;
                double t = RhinoCurveEndpointSampler.NormalizedFractionToParameter(crv.Domain, anchor.CurveParamT);
                _side2Point = crv.PointAt(t);
            }
        }

        protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
        {
            try
            {
                base.CalculateBoundingBox(e);
                if (_side1Curve is not null)
                    e.IncludeBoundingBox(_side1Curve.GetBoundingBox(false));
                if (_side1Point.IsValid)
                    e.IncludeBoundingBox(new BoundingBox(_side1Point, _side1Point));
                if (_side2Curve is not null)
                    e.IncludeBoundingBox(_side2Curve.GetBoundingBox(false));
                if (_side2Point.IsValid)
                    e.IncludeBoundingBox(new BoundingBox(_side2Point, _side2Point));
            }
            catch
            {
                // Never allow display conduit exceptions to destabilize Rhino viewports.
            }
        }

        protected override void DrawOverlay(DrawEventArgs e)
        {
            try
            {
                if (_side1Curve is not null)
                    e.Display.DrawCurve(_side1Curve, PinkColor, 3);
                if (_side1Point.IsValid)
                    e.Display.DrawPoint(_side1Point, PointStyle.RoundControlPoint, 7, PinkColor);
                if (_side2Curve is not null)
                    e.Display.DrawCurve(_side2Curve, YellowColor, 3);
                if (_side2Point.IsValid)
                    e.Display.DrawPoint(_side2Point, PointStyle.RoundControlPoint, 7, YellowColor);
            }
            catch
            {
                // Never allow display conduit exceptions to destabilize Rhino viewports.
            }
        }

        public void Dispose()
        {
            Enabled = false;
            _side1Curve?.Dispose();
            _side1Curve = null;
            _side2Curve?.Dispose();
            _side2Curve = null;
        }
    }
}
