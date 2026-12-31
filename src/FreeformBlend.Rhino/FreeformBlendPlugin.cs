using System;
using System.Runtime.InteropServices;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Extend;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.PlanarizeCurve;
using FreeformBlend.Core.PlanarizeHull;
using FreeformBlend.Core.Rail;
using FreeformBlend.Core.Smooth;
using FreeformBlend.Core.Solver;
using FreeformBlend.Core.Square;
using FreeformBlend.Core.Stretch;
using FreeformBlend.Core.SymmetricModeling;
using FreeformBlend.Core.TrimConvert;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.PlugIns;

[assembly: PlugInDescription(DescriptionType.Organization, "NTR Alias")]
[assembly: PlugInDescription(DescriptionType.WebSite, "")]
[assembly: Guid("9C4F7A12-3E8B-4D19-A2E6-5B8C1F0E4A91")]

namespace FreeformBlend.Rhino;

/// <summary>
/// Rhino 9 plugin entry point for Alias-style Freeform Blend surfacing.
/// Loads at startup so saved Freeform Blend surfaces automatically maintain live construction history,
/// and persists user Control Options preferences across sessions.
/// </summary>
public sealed class FreeformBlendPlugin : PlugIn
{
    public static FreeformBlendPlugin Instance { get; private set; } = null!;

    public FreeformBlendPlugin()
    {
        Instance = this;
    }

    public override PlugInLoadTime LoadTime => PlugInLoadTime.AtStartup;

    protected override LoadReturnCode OnLoad(ref string errorMessage)
    {
        BlendHistoryManager.RegisterHandler(new AlignHistoryHandler());
        BlendHistoryManager.RegisterHandler(new CurveAlignHistoryHandler());
        BlendHistoryManager.RegisterHandler(new SymmetryAlignHistoryHandler());
        BlendHistoryManager.RegisterHandler(new SquareHistoryHandler());
        BlendHistoryManager.RegisterHandler(new RailHistoryHandler());
        BlendHistoryManager.RegisterHandler(new FilletHistoryHandler());
        BlendHistoryManager.RegisterHandler(new CurveFilletHistoryHandler());
        BlendHistoryManager.RegisterHandler(new SymmetricModelingHistoryHandler());
        BlendHistoryManager.RegisterHandler(new DraftHistoryHandler());
        BlendHistoryManager.RegisterHandler(new AcceleratedSurfaceHistoryHandler());
        BlendHistoryManager.Start();
        return LoadReturnCode.Success;
    }

    protected override void OnShutdown()
    {
        ActiveSessionManager.CancelActiveSession();
        BlendEditSession.CloseActiveSession();
        CurveBlendSession.CloseActiveSession();
        BlendHistoryManager.Stop();
        base.OnShutdown();
    }

    /// <summary>
    /// Applies persisted user tool options and Control Options preferences to a newly created BlendDefinition,
    /// while preserving per-geometry state (edge references, auto-detected flip direction, range/param/custom CVs).
    /// </summary>
    public void ApplyUserPreferences(BlendDefinition def, bool side1HasSurface, bool side2HasSurface)
    {
        // Control Options are always restored.
        def.AutoUpdateHistory = Settings.GetBool("Pref.AutoUpdateHistory", def.AutoUpdateHistory);
        def.ShowControlPolygon = Settings.GetBool("Pref.ShowControlPolygon", def.ShowControlPolygon);
        def.ShowContinuityLabels = Settings.GetBool("Pref.ShowContinuityLabels", def.ShowContinuityLabels);
        def.G2Metric = (G2MetricMode)System.Math.Clamp(Settings.GetInteger("Pref.G2Metric", (int)def.G2Metric), 0, 1);
        def.DragUpdate = (DragUpdateMode)System.Math.Clamp(Settings.GetInteger("Pref.DragUpdate", (int)def.DragUpdate), 0, 2);
        def.DragSensitivity = System.Math.Clamp(Settings.GetDouble("Pref.DragSensitivityPct", def.DragSensitivity), 0.0, 100.0);

        bool hasExplicitPref = Settings.GetBool("Pref.HasSavedExplicit", false);
        if (!Settings.GetBool("Pref.HasSavedToolOptions", false))
        {
            if (hasExplicitPref)
            {
                def.Parameters = def.Parameters with
                {
                    ExplicitControl = Settings.GetBool("Pref.ExplicitControl", def.Parameters.ExplicitControl)
                };
            }
            return;
        }

        var p = def.Parameters;
        bool isMultiChain = def.Side1Segments.Count > 1 || def.Side2Segments.Count > 1;
        var savedS1Cont = (ContinuityOrder)System.Math.Clamp(Settings.GetInteger("Pref.Side1Continuity", (int)p.Side1Continuity), 0, 3);
        var savedS2Cont = (ContinuityOrder)System.Math.Clamp(Settings.GetInteger("Pref.Side2Continuity", (int)p.Side2Continuity), 0, 3);
        var effS1Cont = side1HasSurface ? savedS1Cont : ContinuityOrder.G0;
        var effS2Cont = side2HasSurface ? savedS2Cont : ContinuityOrder.G0;

        // Preserve geometry-probed UDegree/USpans from the current input surfaces/curves so Explicit mode
        // always initializes from the highest input degree/spans before the user edits them manually.
        int uDegree = System.Math.Clamp(p.UDegree, 1, 9);
        int uSpans = System.Math.Clamp(p.USpans, 1, SingleSpanBlendSolver.MaxExplicitSpans);
        int vSpans = 1;
        var outputType = isMultiChain
            ? p.OutputType
            : (BlendOutputType)System.Math.Clamp(Settings.GetInteger("Pref.OutputType", (int)p.OutputType), 0, 1);
        var crownMode = (CrownMode)System.Math.Clamp(Settings.GetInteger("Pref.CrownMode", (int)p.CrownMode), 0, 2);
        double maxCrown = crownMode == CrownMode.Proportional ? 0.50 : 50.0;

        var updated = p with
        {
            Side1Continuity = effS1Cont,
            Side2Continuity = effS2Cont,
            BlendControl = (BlendControlMode)System.Math.Clamp(Settings.GetInteger("Pref.BlendControl", (int)p.BlendControl), 0, 2),
            SymmetricFormFactor = Settings.GetBool("Pref.SymmetricFormFactor", p.SymmetricFormFactor),
            CustomLockSideScales = Settings.GetBool("Pref.CustomLockSideScales", p.CustomLockSideScales),
            CustomFree3DCvDrag = Settings.GetBool("Pref.CustomFree3DCvDrag", p.CustomFree3DCvDrag),
            FormFactor1 = System.Math.Clamp(Settings.GetDouble("Pref.FormFactor1", p.FormFactor1), 0.10, 4.00),
            FormFactor2 = System.Math.Clamp(Settings.GetDouble("Pref.FormFactor2", p.FormFactor2), 0.10, 4.00),
            UnifiedFormFactor = System.Math.Clamp(Settings.GetDouble("Pref.UnifiedFormFactor", p.UnifiedFormFactor), 0.10, 2.00),
            CrownMode = crownMode,
            Crown = System.Math.Clamp(Settings.GetDouble("Pref.Crown", p.Crown), 0.0, maxCrown),
            FlipCrown = Settings.GetBool("Pref.FlipCrown", p.FlipCrown),
            CrownShape = System.Math.Clamp(Settings.GetDouble("Pref.CrownShape", p.CrownShape), 0.20, 2.00),
            CrownPosition = System.Math.Clamp(Settings.GetDouble("Pref.CrownPositionSym", p.CrownPosition), -1.0, 1.0),
            ExplicitControl = Settings.GetBool("Pref.ExplicitControl", p.ExplicitControl),
            UDegree = uDegree,
            USpans = uSpans,
            VSpans = vSpans,
            SurfaceStructure = (uSpans > 1 || vSpans > 1)
                ? BlendSurfaceStructure.ExplicitMultiSpan
                : BlendSurfaceStructure.SingleSpanBezier,
            FairingWeight = System.Math.Clamp(Settings.GetDouble("Pref.FairingWeight", p.FairingWeight), 0.0, 0.05),
            StartAlign = (EdgeAlignMode)System.Math.Clamp(Settings.GetInteger("Pref.StartAlign", (int)p.StartAlign), 0, 8),
            InteriorFlow = (InteriorFlowMode)System.Math.Clamp(Settings.GetInteger("Pref.InteriorFlow", (int)p.InteriorFlow), 0, 4),
            EndAlign = (EdgeAlignMode)System.Math.Clamp(Settings.GetInteger("Pref.EndAlign", (int)p.EndAlign), 0, 8),
            OutputType = outputType,
            BezierSurfaces = Settings.GetBool("Pref.BezierSurfaces", p.BezierSurfaces),
            ShortEdgeTolerance = System.Math.Clamp(Settings.GetDouble("Pref.ShortEdgeTolerance", p.ShortEdgeTolerance), 0.0001, 100.0),
            UseExactCvToCv = Settings.GetBool("Pref.UseExactCvToCvV2", p.UseExactCvToCv)
        };

        int vDegree = System.Math.Clamp(updated.MinimumVDegree(side1HasSurface, side2HasSurface), 1, 9);
        def.Parameters = updated with { VDegree = vDegree };
    }

    /// <summary>
    /// Persists only the UI and document Control Options preferences (used when committing Query Edit
    /// sessions so editing a specialized historical blend does not overwrite new-blend tool defaults).
    /// </summary>
    public void SaveControlOptionsPreferences(BlendDefinition def)
    {
        Settings.SetBool("Pref.AutoUpdateHistory", def.AutoUpdateHistory);
        Settings.SetBool("Pref.ShowControlPolygon", def.ShowControlPolygon);
        Settings.SetBool("Pref.ShowContinuityLabels", def.ShowContinuityLabels);
        Settings.SetInteger("Pref.G2Metric", (int)def.G2Metric);
        Settings.SetInteger("Pref.DragUpdate", (int)def.DragUpdate);
        Settings.SetDouble("Pref.DragSensitivityPct", System.Math.Clamp(def.DragSensitivity, 0.0, 100.0));
    }

    /// <summary>
    /// Saves the user's reusable tool options and Control Options preferences across sessions.
    /// Per-edge instance state (Flip, Range, Parameter shift, Custom CV offsets) is intentionally excluded.
    /// Continuity preferences are only persisted for sides that actually reference a surface edge so
    /// curve-to-surface blends never overwrite global G2 defaults with G0.
    /// </summary>
    public void SaveUserPreferences(
        BlendDefinition def,
        bool markToolOptionsSaved = true,
        bool side1HasSurface = true,
        bool side2HasSurface = true)
    {
        Settings.SetBool("Pref.HasSavedToolOptions", markToolOptionsSaved);
        SaveControlOptionsPreferences(def);

        var p = def.Parameters;
        if (side1HasSurface)
            Settings.SetInteger("Pref.Side1Continuity", (int)p.Side1Continuity);
        if (side2HasSurface)
            Settings.SetInteger("Pref.Side2Continuity", (int)p.Side2Continuity);
        Settings.SetInteger("Pref.BlendControl", (int)p.BlendControl);
        Settings.SetBool("Pref.SymmetricFormFactor", p.SymmetricFormFactor);
        Settings.SetBool("Pref.CustomLockSideScales", p.CustomLockSideScales);
        Settings.SetBool("Pref.CustomFree3DCvDrag", p.CustomFree3DCvDrag);
        Settings.SetDouble("Pref.FormFactor1", p.FormFactor1);
        Settings.SetDouble("Pref.FormFactor2", p.FormFactor2);
        Settings.SetDouble("Pref.UnifiedFormFactor", p.UnifiedFormFactor);
        Settings.SetInteger("Pref.CrownMode", (int)p.CrownMode);
        Settings.SetDouble("Pref.Crown", p.Crown);
        Settings.SetBool("Pref.FlipCrown", p.FlipCrown);
        Settings.SetDouble("Pref.CrownShape", p.CrownShape);
        Settings.SetDouble("Pref.CrownPositionSym", System.Math.Clamp(p.CrownPosition, -1.0, 1.0));
        Settings.SetBool("Pref.ExplicitControl", p.ExplicitControl);
        Settings.SetInteger("Pref.UDegree", p.UDegree);
        Settings.SetInteger("Pref.USpans", p.USpans);
        Settings.SetInteger("Pref.VDegree", p.VDegree);
        Settings.SetInteger("Pref.VSpans", p.VSpans);
        Settings.SetDouble("Pref.FairingWeight", p.FairingWeight);
        Settings.SetInteger("Pref.StartAlign", (int)p.StartAlign);
        Settings.SetInteger("Pref.InteriorFlow", (int)p.InteriorFlow);
        Settings.SetInteger("Pref.EndAlign", (int)p.EndAlign);
        Settings.SetInteger("Pref.OutputType", (int)p.OutputType);
        Settings.SetBool("Pref.BezierSurfaces", p.BezierSurfaces);
        Settings.SetDouble("Pref.ShortEdgeTolerance", p.ShortEdgeTolerance);
        Settings.SetBool("Pref.UseExactCvToCvV2", p.UseExactCvToCv);
    }

    public void SaveExplicitPreference(bool explicitControl)
    {
        Settings.SetBool("Pref.ExplicitControl", explicitControl);
        Settings.SetBool("Pref.HasSavedExplicit", true);
    }

    /// <summary>
    /// Restores all persisted user tool options and Control Options preferences to factory defaults.
    /// </summary>
    public void ResetUserPreferences()
    {
        var defaults = new BlendDefinition();
        SaveUserPreferences(defaults, markToolOptionsSaved: false);
        Settings.SetBool("Pref.HasSavedExplicit", false);
    }

    /// <summary>
    /// Attempts to read the last saved screen coordinates of the floating control window.
    /// </summary>
    public bool TryGetDialogLocation(out int x, out int y)
    {
        if (!Settings.GetBool("UI.HasDialogLocation", false))
        {
            x = 0;
            y = 0;
            return false;
        }

        x = Settings.GetInteger("UI.DialogLocationX", 0);
        y = Settings.GetInteger("UI.DialogLocationY", 0);
        return true;
    }

    /// <summary>
    /// Persists the floating control window's screen coordinates across sessions.
    /// </summary>
    public void SaveDialogLocation(int x, int y)
    {
        Settings.SetBool("UI.HasDialogLocation", true);
        Settings.SetInteger("UI.DialogLocationX", x);
        Settings.SetInteger("UI.DialogLocationY", y);
    }

    /// <summary>
    /// Applies persisted Freeform Curve Blend tool options and Control Options preferences to a newly created definition.
    /// Alignment defaults to CurveFlow for all inputs and gracefully falls back from SurfaceFlow when a side has no parent surface.
    /// </summary>
    public void ApplyCurveUserPreferences(CurveBlendDefinition def, bool assumeSurfaceCapable = false)
    {
        def.CreateMetadata = true;
        def.CreateHistory = Settings.GetBool("CurvePref.CreateHistory", def.CreateHistory);
        def.ShowControlPolygon = Settings.GetBool("CurvePref.ShowControlPolygon", def.ShowControlPolygon);

        if (!Settings.GetBool("CurvePref.HasSavedToolOptions", false))
            return;

        var p = def.Parameters;
        var savedS1Align = (CurveAlignMode)System.Math.Clamp(
            Settings.GetInteger("CurvePref.Side1Alignment", (int)CurveAlignMode.CurveFlow), 0, 3);
        var savedS2Align = (CurveAlignMode)System.Math.Clamp(
            Settings.GetInteger("CurvePref.Side2Alignment", (int)CurveAlignMode.CurveFlow), 0, 3);

        if (!assumeSurfaceCapable)
        {
            if (!def.Side1Anchor.HasSurface && savedS1Align == CurveAlignMode.SurfaceFlow)
                savedS1Align = CurveAlignMode.CurveFlow;
            if (!def.Side2Anchor.HasSurface && savedS2Align == CurveAlignMode.SurfaceFlow)
                savedS2Align = CurveAlignMode.CurveFlow;
        }

        def.Parameters = p with
        {
            Side1Continuity = (ContinuityOrder)System.Math.Clamp(Settings.GetInteger("CurvePref.Side1Continuity", (int)ContinuityOrder.G2), 0, 3),
            Side2Continuity = (ContinuityOrder)System.Math.Clamp(Settings.GetInteger("CurvePref.Side2Continuity", (int)ContinuityOrder.G2), 0, 3),
            Side1Alignment = savedS1Align,
            Side2Alignment = savedS2Align,
            Planar = Settings.GetBool("CurvePref.Planar", false),
            ClosestPoint = Settings.GetBool("CurvePref.ClosestPoint", false),
            BlendControl = (CurveBlendControlMode)System.Math.Clamp(Settings.GetInteger("CurvePref.BlendControl", (int)CurveBlendControlMode.Shape), 0, 1),
            FormFactor = System.Math.Clamp(Settings.GetDouble("CurvePref.FormFactor", 1.0), 0.1, 2.0),
            LockShapeControls = Settings.GetBool("CurvePref.LockShapeControls", true),
            Side1Shape = System.Math.Clamp(Settings.GetDouble("CurvePref.Side1Shape", 1.0), 0.05, 5.0),
            Side2Shape = System.Math.Clamp(Settings.GetDouble("CurvePref.Side2Shape", 1.0), 0.05, 5.0),
            Rebuild = (assumeSurfaceCapable || def.SupportsRebuild) && Settings.GetBool("CurvePref.Rebuild", false)
        };
    }

    /// <summary>
    /// Persists only the Control Options preferences for Freeform Curve Blend (used when committing Query Edit sessions).
    /// </summary>
    public void SaveCurveControlOptionsPreferences(CurveBlendDefinition def)
    {
        Settings.SetBool("CurvePref.CreateHistory", def.CreateHistory);
        Settings.SetBool("CurvePref.ShowControlPolygon", def.ShowControlPolygon);
    }

    /// <summary>
    /// Saves reusable Freeform Curve Blend tool options and Control Options preferences across sessions.
    /// </summary>
    public void SaveCurveUserPreferences(CurveBlendDefinition def, bool markToolOptionsSaved = true)
    {
        Settings.SetBool("CurvePref.HasSavedToolOptions", markToolOptionsSaved);
        SaveCurveControlOptionsPreferences(def);

        var p = def.Parameters;
        Settings.SetInteger("CurvePref.Side1Continuity", (int)p.Side1Continuity);
        Settings.SetInteger("CurvePref.Side2Continuity", (int)p.Side2Continuity);
        // Do not overwrite a saved SurfaceFlow preference when committing a free-curve input that fell back to CurveFlow.
        if (!markToolOptionsSaved || def.Side1Anchor.HasSurface || p.Side1Alignment != CurveAlignMode.CurveFlow
            || Settings.GetInteger("CurvePref.Side1Alignment", (int)CurveAlignMode.CurveFlow) != (int)CurveAlignMode.SurfaceFlow)
        {
            Settings.SetInteger("CurvePref.Side1Alignment", (int)p.Side1Alignment);
        }
        if (!markToolOptionsSaved || def.Side2Anchor.HasSurface || p.Side2Alignment != CurveAlignMode.CurveFlow
            || Settings.GetInteger("CurvePref.Side2Alignment", (int)CurveAlignMode.CurveFlow) != (int)CurveAlignMode.SurfaceFlow)
        {
            Settings.SetInteger("CurvePref.Side2Alignment", (int)p.Side2Alignment);
        }
        Settings.SetBool("CurvePref.Planar", p.Planar);
        Settings.SetBool("CurvePref.ClosestPoint", p.ClosestPoint);
        Settings.SetInteger("CurvePref.BlendControl", (int)p.BlendControl);
        Settings.SetDouble("CurvePref.FormFactor", System.Math.Clamp(p.FormFactor, 0.1, 2.0));
        Settings.SetBool("CurvePref.LockShapeControls", p.LockShapeControls);
        Settings.SetDouble("CurvePref.Side1Shape", System.Math.Clamp(p.Side1Shape, 0.05, 5.0));
        Settings.SetDouble("CurvePref.Side2Shape", System.Math.Clamp(p.Side2Shape, 0.05, 5.0));
        if (def.SupportsRebuild || !markToolOptionsSaved)
            Settings.SetBool("CurvePref.Rebuild", p.Rebuild);
    }

    /// <summary>
    /// Restores all persisted Freeform Curve Blend preferences to factory defaults (CurveFlow, G2, Shape, Lock=true, Metadata=true, History=true).
    /// </summary>
    public void ResetCurveUserPreferences()
    {
        var defaults = new CurveBlendDefinition();
        SaveCurveUserPreferences(defaults, markToolOptionsSaved: false);
    }

    /// <summary>
    /// Attempts to read the last saved screen coordinates of the Freeform Curve Blend floating control window.
    /// </summary>
    public bool TryGetCurveDialogLocation(out int x, out int y)
    {
        if (!Settings.GetBool("UI.CurveHasDialogLocation", false))
        {
            x = 0;
            y = 0;
            return false;
        }

        x = Settings.GetInteger("UI.CurveDialogLocationX", 0);
        y = Settings.GetInteger("UI.CurveDialogLocationY", 0);
        return true;
    }

    /// <summary>
    /// Persists the Freeform Curve Blend floating control window's screen coordinates across sessions.
    /// </summary>
    public void SaveCurveDialogLocation(int x, int y)
    {
        Settings.SetBool("UI.CurveHasDialogLocation", true);
        Settings.SetInteger("UI.CurveDialogLocationX", x);
        Settings.SetInteger("UI.CurveDialogLocationY", y);
    }

    /// <summary>
    /// Applies persisted Symmetry Align tool options and Control Options preferences to a newly created definition.
    /// </summary>
    public void ApplySymmetryAlignUserPreferences(SymmetryAlignDefinition def)
    {
        def.ShowSymmetryPlane = Settings.GetBool("SymAlignPref.ShowSymmetryPlane", def.ShowSymmetryPlane);
        def.MirrorPreview = Settings.GetBool("SymAlignPref.MirrorPreview", def.MirrorPreview);
        def.ShowControlPolygon = Settings.GetBool("SymAlignPref.ShowControlPolygon", def.ShowControlPolygon);
        def.EnableProxyDisplay = Settings.GetBool("SymAlignPref.EnableProxyDisplay", def.EnableProxyDisplay);
        def.ShowDeviationComb = Settings.GetBool("SymAlignPref.ShowDeviationComb", def.ShowDeviationComb);
        def.CombScale = System.Math.Clamp(Settings.GetDouble("SymAlignPref.CombScale", def.CombScale), 0.0, 10.0);
        def.G2Metric = (G2MetricMode)System.Math.Clamp(Settings.GetInteger("SymAlignPref.G2Metric", (int)def.G2Metric), 0, 1);
        def.DragUpdate = (DragUpdateMode)System.Math.Clamp(Settings.GetInteger("SymAlignPref.DragUpdate", (int)def.DragUpdate), 0, 2);
        def.DragSensitivity = System.Math.Clamp(Settings.GetDouble("SymAlignPref.DragSensitivity", def.DragSensitivity), 0.0, 100.0);
        def.CreateHistory = Settings.GetBool("SymAlignPref.CreateHistory", def.CreateHistory);

        if (!Settings.GetBool("SymAlignPref.HasSavedOptions", false))
            return;

        var p = def.Parameters;
        var savedSource = (SymmetryPlaneSource)System.Math.Clamp(
            Settings.GetInteger("SymAlignPref.PlaneSource", (int)SymmetryPlaneSource.WorldXZ), 0, 3);
        // Never restore PickedPlane across brand-new sessions because a picked plane is per-scene.
        def.Parameters = p with
        {
            PlaneSource = savedSource,
            Continuity = (ContinuityOrder)System.Math.Clamp(Settings.GetInteger("SymAlignPref.Continuity", (int)p.Continuity), 0, 3),
            ProjectForPosition = Settings.GetBool("SymAlignPref.ProjectForPosition", p.ProjectForPosition),
            ExplicitControl = Settings.GetBool("SymAlignPref.ExplicitControl", false),
            ModifyMode = (AlignModifyMode)System.Math.Clamp(Settings.GetInteger("SymAlignPref.ModifyMode", (int)p.ModifyMode), 0, 1),
            ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(Settings.GetInteger("SymAlignPref.ContinuityCheck", (int)p.ContinuityCheck), 0, 4),
            MakeNonRational = Settings.GetBool("SymAlignPref.MakeNonRational", p.MakeNonRational)
        };
    }

    /// <summary>
    /// Persists Symmetry Align Control Options and (when creating new features) tool options across sessions.
    /// </summary>
    public void SaveSymmetryAlignUserPreferences(SymmetryAlignDefinition def, bool isEditMode)
    {
        Settings.SetBool("SymAlignPref.ShowSymmetryPlane", def.ShowSymmetryPlane);
        Settings.SetBool("SymAlignPref.MirrorPreview", def.MirrorPreview);
        Settings.SetBool("SymAlignPref.ShowControlPolygon", def.ShowControlPolygon);
        Settings.SetBool("SymAlignPref.EnableProxyDisplay", def.EnableProxyDisplay);
        Settings.SetBool("SymAlignPref.ShowDeviationComb", def.ShowDeviationComb);
        Settings.SetDouble("SymAlignPref.CombScale", def.CombScale);
        Settings.SetInteger("SymAlignPref.G2Metric", (int)def.G2Metric);
        Settings.SetInteger("SymAlignPref.DragUpdate", (int)def.DragUpdate);
        Settings.SetDouble("SymAlignPref.DragSensitivity", def.DragSensitivity);
        Settings.SetBool("SymAlignPref.CreateHistory", def.CreateHistory);

        if (isEditMode)
            return;

        var p = def.Parameters;
        Settings.SetBool("SymAlignPref.HasSavedOptions", true);
        if (p.PlaneSource != SymmetryPlaneSource.PickedPlane)
            Settings.SetInteger("SymAlignPref.PlaneSource", (int)p.PlaneSource);
        Settings.SetInteger("SymAlignPref.Continuity", (int)p.Continuity);
        Settings.SetBool("SymAlignPref.ProjectForPosition", p.ProjectForPosition);
        Settings.SetBool("SymAlignPref.ExplicitControl", p.ExplicitControl);
        Settings.SetInteger("SymAlignPref.ModifyMode", (int)p.ModifyMode);
        Settings.SetInteger("SymAlignPref.ContinuityCheck", (int)p.ContinuityCheck);
        Settings.SetBool("SymAlignPref.MakeNonRational", p.MakeNonRational);
    }

    /// <summary>
    /// Applies persisted Freeform Square Control Options and tool defaults to a newly created SquareDefinition,
    /// clamping per-edge continuity to G0 when a boundary has no support surface.
    /// </summary>
    public void ApplySquareUserPreferences(SquareDefinition def, bool[]? edgeHasSurface = null)
    {
        def.AutoUpdateHistory = Settings.GetBool("SquarePref.AutoUpdateHistory", def.AutoUpdateHistory);
        def.ShowControlPolygon = Settings.GetBool("SquarePref.ShowControlPolygon", def.ShowControlPolygon);
        def.ShowContinuityLabels = Settings.GetBool("SquarePref.ShowContinuityLabels", def.ShowContinuityLabels);
        def.ShowDeviationComb = Settings.GetBool("SquarePref.ShowDeviationComb", def.ShowDeviationComb);
        def.CombScale = System.Math.Clamp(Settings.GetDouble("SquarePref.CombScale", def.CombScale), 0.0, 10.0);
        def.G2Metric = (G2MetricMode)System.Math.Clamp(Settings.GetInteger("SquarePref.G2Metric", (int)def.G2Metric), 0, 1);
        def.DragUpdate = (DragUpdateMode)System.Math.Clamp(Settings.GetInteger("SquarePref.DragUpdate", (int)def.DragUpdate), 0, 2);
        def.DragSensitivity = System.Math.Clamp(Settings.GetDouble("SquarePref.DragSensitivity", def.DragSensitivity), 0.0, 100.0);

        if (!Settings.GetBool("SquarePref.HasSavedOptions", false))
            return;

        var p = def.Parameters;
        for (int i = 0; i < 4; i++)
        {
            bool hasSurf = edgeHasSurface is not null && i < edgeHasSurface.Length
                ? edgeHasSurface[i]
                : def.EdgeHasSupportSurface(i);
            var savedCont = (SquareEdgeContinuity)System.Math.Clamp(
                Settings.GetInteger($"SquarePref.Edge{i + 1}Continuity", (int)p.GetEdge(i).Continuity), 0, 3);
            var effCont = SquareParameters.ResolveEffectiveContinuity(savedCont, hasSurf);
            var existing = p.GetEdge(i);
            p = p.WithEdge(i, existing with
            {
                Continuity = effCont,
                Collinear = Settings.GetBool($"SquarePref.Edge{i + 1}Collinear", existing.Collinear),
                Rebuild = Settings.GetBool($"SquarePref.Edge{i + 1}Rebuild", existing.Rebuild)
            });
        }

        def.Parameters = p with
        {
            BlendType = (SquareBlendType)System.Math.Clamp(
                Settings.GetInteger("SquarePref.BlendType", (int)SquareBlendType.Linear), 0, 1),
            Blend13 = System.Math.Clamp(Settings.GetDouble("SquarePref.Blend13", p.Blend13), 0.0, 1.0),
            Blend24 = System.Math.Clamp(Settings.GetDouble("SquarePref.Blend24", p.Blend24), 0.0, 1.0),
            Influence13 = System.Math.Clamp(Settings.GetDouble("SquarePref.Influence13", 1.0), 0.0, 1.0),
            Influence24 = System.Math.Clamp(Settings.GetDouble("SquarePref.Influence24", 1.0), 0.0, 1.0),
            FairingWeight = System.Math.Clamp(Settings.GetDouble("SquarePref.FairingWeight", p.FairingWeight), 0.0, 1.0),
            ExplicitControl = Settings.GetBool("SquarePref.ExplicitControlV2", false),
            MaxNewSpans = System.Math.Clamp(Settings.GetInteger("SquarePref.MaxNewSpans", 10), 0, 20),
            InsertAtMidpoint = Settings.GetBool("SquarePref.InsertAtMidpoint", true),
            ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(
                Settings.GetInteger("SquarePref.ContinuityCheck", (int)p.ContinuityCheck), 0, 3)
        };
    }

    /// <summary>
    /// Persists only Freeform Square Control Options preferences (used when committing Query Edit sessions).
    /// </summary>
    public void SaveSquareControlOptionsPreferences(SquareDefinition def)
    {
        Settings.SetBool("SquarePref.AutoUpdateHistory", def.AutoUpdateHistory);
        Settings.SetBool("SquarePref.ShowControlPolygon", def.ShowControlPolygon);
        Settings.SetBool("SquarePref.ShowContinuityLabels", def.ShowContinuityLabels);
        Settings.SetBool("SquarePref.ShowDeviationComb", def.ShowDeviationComb);
        Settings.SetDouble("SquarePref.CombScale", System.Math.Clamp(def.CombScale, 0.0, 10.0));
        Settings.SetInteger("SquarePref.G2Metric", (int)def.G2Metric);
        Settings.SetInteger("SquarePref.DragUpdate", (int)def.DragUpdate);
        Settings.SetDouble("SquarePref.DragSensitivity", System.Math.Clamp(def.DragSensitivity, 0.0, 100.0));
    }

    /// <summary>
    /// Persists reusable Freeform Square tool options and Control Options preferences across sessions.
    /// Continuity is only persisted for edges backed by a support surface so curve-only edges do not downgrade defaults.
    /// </summary>
    public void SaveSquareUserPreferences(
        SquareDefinition def,
        bool markToolOptionsSaved = true,
        bool[]? edgeHasSurface = null)
    {
        Settings.SetBool("SquarePref.HasSavedOptions", markToolOptionsSaved);
        SaveSquareControlOptionsPreferences(def);

        var p = def.Parameters;
        for (int i = 0; i < 4; i++)
        {
            bool hasSurf = edgeHasSurface is null || (i < edgeHasSurface.Length && edgeHasSurface[i]);
            var edge = p.GetEdge(i);
            if (hasSurf || !markToolOptionsSaved)
                Settings.SetInteger($"SquarePref.Edge{i + 1}Continuity", (int)edge.Continuity);
            Settings.SetBool($"SquarePref.Edge{i + 1}Collinear", edge.Collinear);
            Settings.SetBool($"SquarePref.Edge{i + 1}Rebuild", edge.Rebuild);
        }

        Settings.SetInteger("SquarePref.BlendType", (int)p.BlendType);
        Settings.SetDouble("SquarePref.Blend13", System.Math.Clamp(p.Blend13, 0.0, 1.0));
        Settings.SetDouble("SquarePref.Blend24", System.Math.Clamp(p.Blend24, 0.0, 1.0));
        Settings.SetDouble("SquarePref.Influence13", System.Math.Clamp(p.Influence13, 0.0, 1.0));
        Settings.SetDouble("SquarePref.Influence24", System.Math.Clamp(p.Influence24, 0.0, 1.0));
        Settings.SetDouble("SquarePref.FairingWeight", System.Math.Clamp(p.FairingWeight, 0.0, 1.0));
        Settings.SetBool("SquarePref.ExplicitControlV2", p.ExplicitControl);
        Settings.SetInteger("SquarePref.MaxNewSpans", System.Math.Clamp(p.MaxNewSpans, 0, 20));
        Settings.SetBool("SquarePref.InsertAtMidpoint", p.InsertAtMidpoint);
        Settings.SetInteger("SquarePref.ContinuityCheck", (int)p.ContinuityCheck);
    }

    /// <summary>
    /// Restores all persisted Freeform Square preferences to factory defaults.
    /// </summary>
    public void ResetSquareUserPreferences()
    {
        var defaults = new SquareDefinition();
        SaveSquareUserPreferences(defaults, markToolOptionsSaved: false);
    }

    /// <summary>
    /// Applies persisted Surface Fillet Control Options and tool defaults to a newly created FilletDefinition.
    /// </summary>
    public void ApplyFilletUserPreferences(FilletDefinition def)
    {
        def.AutoUpdateHistory = Settings.GetBool("FilletPref.AutoUpdateHistory", def.AutoUpdateHistory);
        def.ShowControlPolygon = Settings.GetBool("FilletPref.ShowControlPolygon", def.ShowControlPolygon);
        def.ShowContinuityLabels = Settings.GetBool("FilletPref.ShowContinuityLabels", def.ShowContinuityLabels);
        def.ShowCurvatureComb = Settings.GetBool("FilletPref.ShowCurvatureComb", def.ShowCurvatureComb);
        def.CombCount = System.Math.Clamp(Settings.GetInteger("FilletPref.CombCount", def.CombCount), 1, 15);
        def.CombDensity = System.Math.Clamp(Settings.GetInteger("FilletPref.CombDensity", def.CombDensity), 8, 128);
        def.CombScale = System.Math.Clamp(Settings.GetDouble("FilletPref.CombScale", def.CombScale), 0.05, 20.0);
        def.G2Metric = (G2MetricMode)System.Math.Clamp(Settings.GetInteger("FilletPref.G2Metric", (int)def.G2Metric), 0, 1);
        def.DragUpdate = (DragUpdateMode)System.Math.Clamp(Settings.GetInteger("FilletPref.DragUpdate", (int)def.DragUpdate), 0, 2);
        def.DragSensitivity = System.Math.Clamp(Settings.GetDouble("FilletPref.DragSensitivity", def.DragSensitivity), 0.0, 100.0);

        if (!Settings.GetBool("FilletPref.HasSavedOptions", false))
            return;

        def.TrimType = (FilletTrimType)System.Math.Clamp(Settings.GetInteger("FilletPref.TrimType", (int)def.TrimType), 0, 2);
        def.TrimSide1 = Settings.GetBool("FilletPref.TrimSide1", def.TrimSide1);
        def.TrimSide2 = Settings.GetBool("FilletPref.TrimSide2", def.TrimSide2);

        var p = def.Parameters;
        var crownMode = (CrownMode)System.Math.Clamp(Settings.GetInteger("FilletPref.CrownMode", (int)p.CrownMode), 0, 2);
        double maxCrown = crownMode == CrownMode.Proportional ? 0.50 : 50.0;

        def.Parameters = p with
        {
            ConstructionType = (FilletConstructionType)System.Math.Clamp(Settings.GetInteger("FilletPref.ConstructionType", (int)p.ConstructionType), 0, 2),
            SectionType = SanitizeFilletSectionType(Settings.GetInteger("FilletPref.SectionType", (int)p.SectionType)),
            CurvatureSides = (FilletCurvatureSides)System.Math.Clamp(Settings.GetInteger("FilletPref.CurvatureSides", (int)p.CurvatureSides), 0, 2),
            SpecifyMode = (FilletSpecifyMode)System.Math.Clamp(Settings.GetInteger("FilletPref.SpecifyMode", (int)p.SpecifyMode), 0, 5),
            Size = System.Math.Clamp(Settings.GetDouble("FilletPref.Size", p.Size), 1e-3, 1e6),
            CenterRadius = System.Math.Clamp(Settings.GetDouble("FilletPref.CenterRadius", p.CenterRadius), 1e-3, 1e6),
            FormFactor = System.Math.Clamp(Settings.GetDouble("FilletPref.FormFactor", p.FormFactor), 0.1, 2.0),
            Bias = System.Math.Clamp(Settings.GetDouble("FilletPref.Bias", p.Bias), 0.2, 5.0),
            Lead = System.Math.Clamp(Settings.GetDouble("FilletPref.Lead", p.Lead), 0.2, 5.0),
            UseMinimumRadius = Settings.GetBool("FilletPref.UseMinimumRadius", p.UseMinimumRadius),
            MinimumRadius = System.Math.Clamp(Settings.GetDouble("FilletPref.MinimumRadius", p.MinimumRadius), 1e-3, 1e6),
            CrownMode = crownMode,
            Crown = System.Math.Clamp(Settings.GetDouble("FilletPref.Crown", p.Crown), 0.0, maxCrown),
            FlipCrown = Settings.GetBool("FilletPref.FlipCrown", p.FlipCrown),
            CrownShape = System.Math.Clamp(Settings.GetDouble("FilletPref.CrownShape", p.CrownShape), 0.2, 2.0),
            CrownPosition = System.Math.Clamp(Settings.GetDouble("FilletPref.CrownPosition", p.CrownPosition), -1.0, 1.0),
            StartFlow = SanitizeFilletFlowMode(Settings.GetInteger("FilletPref.StartFlow", (int)p.StartFlow)),
            EndFlow = SanitizeFilletFlowMode(Settings.GetInteger("FilletPref.EndFlow", (int)p.EndFlow)),
            InteriorFlow = (InteriorFlowMode)System.Math.Clamp(Settings.GetInteger("FilletPref.InteriorFlow", (int)p.InteriorFlow), 0, 4),
            ExplicitControl = Settings.GetBool("FilletPref.ExplicitControl", p.ExplicitControl),
            OutputType = (BlendOutputType)System.Math.Clamp(Settings.GetInteger("FilletPref.OutputType", (int)p.OutputType), 0, 1),
            BezierSurfaces = Settings.GetBool("FilletPref.BezierSurfaces", p.BezierSurfaces),
            ShortEdgeTolerance = System.Math.Clamp(Settings.GetDouble("FilletPref.ShortEdgeTolerance", p.ShortEdgeTolerance), 0.0001, 100.0)
        };
    }

    /// <summary>
    /// Persists only Surface Fillet Control Options preferences (used when committing Query Edit sessions).
    /// </summary>
    public void SaveFilletControlOptionsPreferences(FilletDefinition def)
    {
        Settings.SetBool("FilletPref.AutoUpdateHistory", def.AutoUpdateHistory);
        Settings.SetBool("FilletPref.ShowControlPolygon", def.ShowControlPolygon);
        Settings.SetBool("FilletPref.ShowContinuityLabels", def.ShowContinuityLabels);
        Settings.SetBool("FilletPref.ShowCurvatureComb", def.ShowCurvatureComb);
        Settings.SetInteger("FilletPref.CombCount", System.Math.Clamp(def.CombCount, 1, 15));
        Settings.SetInteger("FilletPref.CombDensity", System.Math.Clamp(def.CombDensity, 8, 128));
        Settings.SetDouble("FilletPref.CombScale", System.Math.Clamp(def.CombScale, 0.05, 20.0));
        Settings.SetInteger("FilletPref.G2Metric", (int)def.G2Metric);
        Settings.SetInteger("FilletPref.DragUpdate", (int)def.DragUpdate);
        Settings.SetDouble("FilletPref.DragSensitivity", System.Math.Clamp(def.DragSensitivity, 0.0, 100.0));
    }

    /// <summary>
    /// Persists reusable Surface Fillet tool options and Control Options preferences across sessions.
    /// </summary>
    public void SaveFilletUserPreferences(FilletDefinition def, bool markToolOptionsSaved = true)
    {
        Settings.SetBool("FilletPref.HasSavedOptions", markToolOptionsSaved);
        SaveFilletControlOptionsPreferences(def);

        Settings.SetInteger("FilletPref.TrimType", (int)def.TrimType);
        Settings.SetBool("FilletPref.TrimSide1", def.TrimSide1);
        Settings.SetBool("FilletPref.TrimSide2", def.TrimSide2);

        var p = def.Parameters;
        Settings.SetInteger("FilletPref.ConstructionType", (int)p.ConstructionType);
        Settings.SetInteger("FilletPref.SectionType", (int)p.SectionType);
        Settings.SetInteger("FilletPref.CurvatureSides", (int)p.CurvatureSides);
        Settings.SetInteger("FilletPref.SpecifyMode", (int)p.SpecifyMode);
        Settings.SetDouble("FilletPref.Size", System.Math.Clamp(p.Size, 1e-3, 1e6));
        Settings.SetDouble("FilletPref.CenterRadius", System.Math.Clamp(p.CenterRadius, 1e-3, 1e6));
        Settings.SetDouble("FilletPref.FormFactor", System.Math.Clamp(p.FormFactor, 0.1, 2.0));
        Settings.SetDouble("FilletPref.Bias", System.Math.Clamp(p.Bias, 0.2, 5.0));
        Settings.SetDouble("FilletPref.Lead", System.Math.Clamp(p.Lead, 0.2, 5.0));
        Settings.SetBool("FilletPref.UseMinimumRadius", p.UseMinimumRadius);
        Settings.SetDouble("FilletPref.MinimumRadius", System.Math.Clamp(p.MinimumRadius, 1e-3, 1e6));
        Settings.SetInteger("FilletPref.CrownMode", (int)p.CrownMode);
        Settings.SetDouble("FilletPref.Crown", p.Crown);
        Settings.SetBool("FilletPref.FlipCrown", p.FlipCrown);
        Settings.SetDouble("FilletPref.CrownShape", System.Math.Clamp(p.CrownShape, 0.2, 2.0));
        Settings.SetDouble("FilletPref.CrownPosition", System.Math.Clamp(p.CrownPosition, -1.0, 1.0));
        Settings.SetInteger("FilletPref.StartFlow", (int)p.StartFlow);
        Settings.SetInteger("FilletPref.EndFlow", (int)p.EndFlow);
        Settings.SetInteger("FilletPref.InteriorFlow", (int)p.InteriorFlow);
        Settings.SetBool("FilletPref.ExplicitControl", p.ExplicitControl);
        Settings.SetInteger("FilletPref.OutputType", (int)p.OutputType);
        Settings.SetBool("FilletPref.BezierSurfaces", p.BezierSurfaces);
        Settings.SetDouble("FilletPref.ShortEdgeTolerance", System.Math.Clamp(p.ShortEdgeTolerance, 0.0001, 100.0));
    }

    /// <summary>
    /// Restores all persisted Surface Fillet preferences to factory defaults.
    /// </summary>
    public void ResetFilletUserPreferences()
    {
        var defaults = new FilletDefinition();
        SaveFilletUserPreferences(defaults, markToolOptionsSaved: false);
    }

    /// <summary>
    /// Applies persisted Freeform Curve Fillet Control Options and tool defaults to a newly created definition.
    /// </summary>
    public void ApplyCurveFilletUserPreferences(CurveFilletDefinition def, bool allowTrimWhenUnpicked = false)
    {
        def.AutoUpdateHistory = Settings.GetBool("CurveFilletPref.AutoUpdateHistory", def.AutoUpdateHistory);
        def.ShowCurvatureComb = Settings.GetBool("CurveFilletPref.ShowCurvatureComb", def.ShowCurvatureComb);
        def.CombDensity = System.Math.Clamp(Settings.GetInteger("CurveFilletPref.CombDensity", def.CombDensity), 8, 128);
        def.CombScale = System.Math.Clamp(Settings.GetDouble("CurveFilletPref.CombScale", def.CombScale), 0.05, 20.0);
        def.ShowControlPolygon = Settings.GetBool("CurveFilletPref.ShowControlPolygon", def.ShowControlPolygon);
        def.ShowContinuityLabels = Settings.GetBool("CurveFilletPref.ShowContinuityLabels", def.ShowContinuityLabels);
        def.G2Metric = (G2MetricMode)System.Math.Clamp(Settings.GetInteger("CurveFilletPref.G2Metric", (int)def.G2Metric), 0, 1);
        def.DragSensitivity = System.Math.Clamp(Settings.GetDouble("CurveFilletPref.DragSensitivity", def.DragSensitivity), 0.0, 100.0);

        if (!Settings.GetBool("CurveFilletPref.HasSavedOptions", false))
            return;

        def.TrimSide1 = (allowTrimWhenUnpicked || def.CanTrimSide1) && Settings.GetBool("CurveFilletPref.TrimSide1", def.TrimSide1);
        def.TrimSide2 = (allowTrimWhenUnpicked || def.CanTrimSide2) && Settings.GetBool("CurveFilletPref.TrimSide2", def.TrimSide2);

        var p = def.Parameters;
        def.Parameters = p with
        {
            ConstructionType = (CurveFilletConstructionType)System.Math.Clamp(Settings.GetInteger("CurveFilletPref.ConstructionType", (int)p.ConstructionType), 0, 1),
            SectionType = (FilletSectionType)System.Math.Clamp(Settings.GetInteger("CurveFilletPref.SectionType", (int)p.SectionType), 0, 5),
            CurvatureSide = (FilletCurvatureSides)System.Math.Clamp(Settings.GetInteger("CurveFilletPref.CurvatureSide", (int)p.CurvatureSide), 0, 2),
            SpecifyMode = (CurveFilletSpecifyMode)System.Math.Clamp(Settings.GetInteger("CurveFilletPref.SpecifyMode", (int)p.SpecifyMode), 0, 2),
            ChordalType = (CurveFilletChordalType)System.Math.Clamp(Settings.GetInteger("CurveFilletPref.ChordalType", (int)p.ChordalType), 0, 1),
            Radius = System.Math.Clamp(Settings.GetDouble("CurveFilletPref.Radius", p.Radius), 1e-4, 1e6),
            CenterRadius = System.Math.Clamp(Settings.GetDouble("CurveFilletPref.CenterRadius", p.CenterRadius), 1e-4, 1e6),
            ChordLength = System.Math.Clamp(Settings.GetDouble("CurveFilletPref.ChordLength", p.ChordLength), 1e-4, 1e6),
            FormFactor = System.Math.Clamp(Settings.GetDouble("CurveFilletPref.FormFactor", p.FormFactor), CurveFilletParameters.MinFormFactor, CurveFilletParameters.MaxFormFactor),
            Bias = System.Math.Clamp(Settings.GetDouble("CurveFilletPref.Bias", p.Bias), CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead),
            Lead = System.Math.Clamp(Settings.GetDouble("CurveFilletPref.Lead", p.Lead), CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead),
            UseMinimumRadius = Settings.GetBool("CurveFilletPref.UseMinimumRadius", p.UseMinimumRadius),
            MinimumRadius = System.Math.Clamp(Settings.GetDouble("CurveFilletPref.MinimumRadius", p.MinimumRadius), 1e-3, 1e6),
            PlaneMode = (CurveFilletPlaneMode)System.Math.Clamp(Settings.GetInteger("CurveFilletPref.PlaneMode", (int)p.PlaneMode), 0, 1),
            ExplicitControl = Settings.GetBool("CurveFilletPref.ExplicitControl", p.ExplicitControl),
            Degree = System.Math.Clamp(Settings.GetInteger("CurveFilletPref.Degree", p.Degree), 1, CurveFilletParameters.MaxExplicitDegree),
            Spans = System.Math.Clamp(Settings.GetInteger("CurveFilletPref.Spans", p.Spans), 1, 3)
        };
    }

    /// <summary>
    /// Persists only Freeform Curve Fillet Control Options preferences (used when committing Query Edit sessions).
    /// </summary>
    public void SaveCurveFilletControlOptionsPreferences(CurveFilletDefinition def)
    {
        Settings.SetBool("CurveFilletPref.AutoUpdateHistory", def.AutoUpdateHistory);
        Settings.SetBool("CurveFilletPref.ShowCurvatureComb", def.ShowCurvatureComb);
        Settings.SetInteger("CurveFilletPref.CombDensity", System.Math.Clamp(def.CombDensity, 8, 128));
        Settings.SetDouble("CurveFilletPref.CombScale", System.Math.Clamp(def.CombScale, 0.05, 20.0));
        Settings.SetBool("CurveFilletPref.ShowControlPolygon", def.ShowControlPolygon);
        Settings.SetBool("CurveFilletPref.ShowContinuityLabels", def.ShowContinuityLabels);
        Settings.SetInteger("CurveFilletPref.G2Metric", (int)def.G2Metric);
        Settings.SetDouble("CurveFilletPref.DragSensitivity", System.Math.Clamp(def.DragSensitivity, 0.0, 100.0));
    }

    /// <summary>
    /// Persists reusable Freeform Curve Fillet tool options and Control Options preferences across sessions.
    /// </summary>
    public void SaveCurveFilletUserPreferences(CurveFilletDefinition def, bool markToolOptionsSaved = true)
    {
        Settings.SetBool("CurveFilletPref.HasSavedOptions", markToolOptionsSaved);
        SaveCurveFilletControlOptionsPreferences(def);

        // Only persist free-curve trim preferences when the corresponding side is trimmable or resetting to defaults.
        if (def.CanTrimSide1 || !markToolOptionsSaved)
            Settings.SetBool("CurveFilletPref.TrimSide1", def.TrimSide1);
        if (def.CanTrimSide2 || !markToolOptionsSaved)
            Settings.SetBool("CurveFilletPref.TrimSide2", def.TrimSide2);

        var p = def.Parameters;
        Settings.SetInteger("CurveFilletPref.ConstructionType", (int)p.ConstructionType);
        Settings.SetInteger("CurveFilletPref.SectionType", (int)p.SectionType);
        Settings.SetInteger("CurveFilletPref.CurvatureSide", (int)p.CurvatureSide);
        Settings.SetInteger("CurveFilletPref.SpecifyMode", (int)p.SpecifyMode);
        Settings.SetInteger("CurveFilletPref.ChordalType", (int)p.ChordalType);
        Settings.SetDouble("CurveFilletPref.Radius", System.Math.Clamp(p.Radius, 1e-4, 1e6));
        Settings.SetDouble("CurveFilletPref.CenterRadius", System.Math.Clamp(p.CenterRadius, 1e-4, 1e6));
        Settings.SetDouble("CurveFilletPref.ChordLength", System.Math.Clamp(p.ChordLength, 1e-4, 1e6));
        Settings.SetDouble("CurveFilletPref.FormFactor", System.Math.Clamp(p.FormFactor, CurveFilletParameters.MinFormFactor, CurveFilletParameters.MaxFormFactor));
        Settings.SetDouble("CurveFilletPref.Bias", System.Math.Clamp(p.Bias, CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead));
        Settings.SetDouble("CurveFilletPref.Lead", System.Math.Clamp(p.Lead, CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead));
        Settings.SetBool("CurveFilletPref.UseMinimumRadius", p.UseMinimumRadius);
        Settings.SetDouble("CurveFilletPref.MinimumRadius", System.Math.Clamp(p.MinimumRadius, 1e-3, 1e6));
        Settings.SetInteger("CurveFilletPref.PlaneMode", (int)p.PlaneMode);
        Settings.SetBool("CurveFilletPref.ExplicitControl", p.ExplicitControl);
        Settings.SetInteger("CurveFilletPref.Degree", System.Math.Clamp(p.Degree, 1, CurveFilletParameters.MaxExplicitDegree));
        Settings.SetInteger("CurveFilletPref.Spans", System.Math.Clamp(p.Spans, 1, 3));
    }

    /// <summary>
    /// Restores all persisted Freeform Curve Fillet preferences to factory defaults.
    /// </summary>
    public void ResetCurveFilletUserPreferences()
    {
        var defaults = new CurveFilletDefinition();
        SaveCurveFilletUserPreferences(defaults, markToolOptionsSaved: false);
    }

    /// <summary>Reads the persisted Chain Select preference for FreeformExtend.</summary>
    public bool GetExtendChainSelectPreference() =>
        Settings.GetBool("ExtendPref.ChainSelect", false);

    /// <summary>
    /// Reads persisted UI and tool preferences for FreeformExtend (Along Edge).
    /// </summary>
    public void ReadExtendPreferences(
        out ExtendMeasurementMode measurement,
        out bool chainSelect,
        out bool interContinuityCheck,
        out bool showControlPolygon,
        out double dragSensitivity)
    {
        measurement = (ExtendMeasurementMode)System.Math.Clamp(
            Settings.GetInteger("ExtendPref.Measurement", (int)ExtendMeasurementMode.Distance), 0, 1);
        chainSelect = Settings.GetBool("ExtendPref.ChainSelect", false);
        interContinuityCheck = Settings.GetBool("ExtendPref.InterContinuityCheck", false);
        showControlPolygon = Settings.GetBool("ExtendPref.ShowControlPolygon", false);
        dragSensitivity = System.Math.Clamp(Settings.GetDouble("ExtendPref.DragSensitivity", 0.0), 0.0, 100.0);
    }

    /// <summary>
    /// Persists lightweight UI and tool preferences for FreeformExtend (Along Edge).
    /// </summary>
    public void SaveExtendPreferences(
        ExtendMeasurementMode measurement,
        bool chainSelect,
        bool interContinuityCheck,
        bool showControlPolygon,
        double dragSensitivity)
    {
        Settings.SetInteger("ExtendPref.Measurement", (int)measurement);
        Settings.SetBool("ExtendPref.ChainSelect", chainSelect);
        Settings.SetBool("ExtendPref.InterContinuityCheck", interContinuityCheck);
        Settings.SetBool("ExtendPref.ShowControlPolygon", showControlPolygon);
        Settings.SetDouble("ExtendPref.DragSensitivity", System.Math.Clamp(dragSensitivity, 0.0, 100.0));
    }

    /// <summary>
    /// Reads persisted UI and tool preferences for FreeformPlanarizeHull (defaults to ViewBased plane).
    /// </summary>
    public PlanarizeHullParameters ReadPlanarizeHullPreferences()
    {
        return new PlanarizeHullParameters
        {
            Type = (PlanarizeHullType)System.Math.Clamp(
                Settings.GetInteger("PlanarizeHullPref.Type", (int)PlanarizeHullType.Single), 0, 3),
            PlaneMode = (PlanarizePlaneMode)System.Math.Clamp(
                Settings.GetInteger("PlanarizeHullPref.PlaneMode", (int)PlanarizePlaneMode.ViewBased), 0, 1),
            IncludeEdges = Settings.GetBool("PlanarizeHullPref.IncludeEdges", false),
            Iterations = System.Math.Clamp(
                Settings.GetInteger("PlanarizeHullPref.Iterations", PlanarizeHullParameters.DefaultIterations),
                PlanarizeHullParameters.MinIterations,
                PlanarizeHullParameters.MaxIterations),
            ProjectVector = (PlanarizeProjectVector)System.Math.Clamp(
                Settings.GetInteger("PlanarizeHullPref.ProjectVector", (int)PlanarizeProjectVector.Adaptive), 0, 2),
            ProxyDisplay = Settings.GetBool("PlanarizeHullPref.ProxyDisplay", true),
            CheckDeviation = Settings.GetBool("PlanarizeHullPref.CheckDeviation", false),
            ShowPlane = Settings.GetBool("PlanarizeHullPref.ShowPlane", false)
        };
    }

    /// <summary>
    /// Persists UI and tool preferences for FreeformPlanarizeHull across sessions.
    /// </summary>
    public void SavePlanarizeHullPreferences(PlanarizeHullParameters p)
    {
        if (p is null)
            return;

        Settings.SetInteger("PlanarizeHullPref.Type", (int)p.Type);
        Settings.SetInteger("PlanarizeHullPref.PlaneMode", (int)p.PlaneMode);
        Settings.SetBool("PlanarizeHullPref.IncludeEdges", p.IncludeEdges);
        Settings.SetInteger("PlanarizeHullPref.Iterations", p.EffectiveIterations);
        Settings.SetInteger("PlanarizeHullPref.ProjectVector", (int)p.ProjectVector);
        Settings.SetBool("PlanarizeHullPref.ProxyDisplay", p.ProxyDisplay);
        Settings.SetBool("PlanarizeHullPref.CheckDeviation", p.CheckDeviation);
        Settings.SetBool("PlanarizeHullPref.ShowPlane", p.ShowPlane);
    }

    /// <summary>
    /// Reads persisted UI and tool preferences for FreeformCurvePlanarize.
    /// </summary>
    public CurvePlanarizeParameters ReadCurvePlanarizePreferences()
    {
        return new CurvePlanarizeParameters
        {
            PlaneMode = (CurvePlanarizePlaneMode)System.Math.Clamp(
                Settings.GetInteger("CurvePlanarizePref.PlaneMode", (int)CurvePlanarizePlaneMode.Best), 0, 2),
            LockEnds = Settings.GetBool("CurvePlanarizePref.LockEnds", false),
            KeepOriginals = Settings.GetBool("CurvePlanarizePref.KeepOriginals", false),
            ProxyDisplay = Settings.GetBool("CurvePlanarizePref.ProxyDisplay", true),
            CheckDeviation = Settings.GetBool("CurvePlanarizePref.CheckDeviation", false),
            ShowPlane = Settings.GetBool("CurvePlanarizePref.ShowPlane", false)
        };
    }

    /// <summary>
    /// Persists UI and tool preferences for FreeformCurvePlanarize across sessions.
    /// </summary>
    public void SaveCurvePlanarizePreferences(CurvePlanarizeParameters p)
    {
        if (p is null)
            return;

        Settings.SetInteger("CurvePlanarizePref.PlaneMode", (int)p.PlaneMode);
        Settings.SetBool("CurvePlanarizePref.LockEnds", p.LockEnds);
        Settings.SetBool("CurvePlanarizePref.KeepOriginals", p.KeepOriginals);
        Settings.SetBool("CurvePlanarizePref.ProxyDisplay", p.ProxyDisplay);
        Settings.SetBool("CurvePlanarizePref.CheckDeviation", p.CheckDeviation);
        Settings.SetBool("CurvePlanarizePref.ShowPlane", p.ShowPlane);
    }

    /// <summary>
    /// Reads persisted UI and tool preferences for FreeformCurveStretch.
    /// </summary>
    public CurveStretchPreferences ReadCurveStretchPreferences()
    {
        return new CurveStretchPreferences
        {
            ParameterMode = (CurveStretchParameterMode)System.Math.Clamp(
                Settings.GetInteger("CurveStretchPref.ParameterMode", (int)CurveStretchParameterMode.Locked), 0, 1),
            KeepOriginals = Settings.GetBool("CurveStretchPref.KeepOriginals", false),
            ShowControlPolygon = Settings.GetBool("CurveStretchPref.ShowControlPolygonV2", true),
            ProxyDisplay = Settings.GetBool("CurveStretchPref.ProxyDisplay", true),
            ShowCurvatureComb = Settings.GetBool("CurveStretchPref.ShowCurvatureComb", false),
            CombScale = System.Math.Clamp(Settings.GetDouble("CurveStretchPref.CombScale", 1.0), 0.05, 20.0),
            CombDensity = System.Math.Clamp(Settings.GetInteger("CurveStretchPref.CombDensity", 48), 12, 160),
            DragSensitivity = System.Math.Clamp(Settings.GetDouble("CurveStretchPref.DragSensitivity", 0.0), 0.0, 100.0)
        };
    }

    /// <summary>
    /// Persists UI and tool preferences for FreeformCurveStretch across sessions.
    /// </summary>
    public void SaveCurveStretchPreferences(CurveStretchPreferences p)
    {
        if (p is null)
            return;

        Settings.SetInteger("CurveStretchPref.ParameterMode", (int)p.ParameterMode);
        Settings.SetBool("CurveStretchPref.KeepOriginals", p.KeepOriginals);
        Settings.SetBool("CurveStretchPref.ShowControlPolygonV2", p.ShowControlPolygon);
        Settings.SetBool("CurveStretchPref.ProxyDisplay", p.ProxyDisplay);
        Settings.SetBool("CurveStretchPref.ShowCurvatureComb", p.ShowCurvatureComb);
        Settings.SetDouble("CurveStretchPref.CombScale", System.Math.Clamp(p.CombScale, 0.05, 20.0));
        Settings.SetInteger("CurveStretchPref.CombDensity", System.Math.Clamp(p.CombDensity, 12, 160));
        Settings.SetDouble("CurveStretchPref.DragSensitivity", System.Math.Clamp(p.DragSensitivity, 0.0, 100.0));
    }

    /// <summary>
    /// Applies persisted FreeformSymmetricModeling preferences to a new definition.
    /// Per-scene custom planes (TwoPoints, ThreePoints, PickedPlane) are never restored across brand-new sessions.
    /// </summary>
    public void ApplySymmetricModelingUserPreferences(SymmetricModelingDefinition def)
    {
        if (def is null)
            return;

        def.CreateHistory = Settings.GetBool("SymModelPref.CreateHistory", def.CreateHistory);
        def.ShowSymmetryPlane = Settings.GetBool("SymModelPref.ShowSymmetryPlane", def.ShowSymmetryPlane);
        def.ShowControlHull = Settings.GetBool("SymModelPref.ShowControlHull", def.ShowControlHull);
        def.ShowOriginalGhost = Settings.GetBool("SymModelPref.ShowOriginalGhost", def.ShowOriginalGhost);

        int rawMode = System.Math.Clamp(Settings.GetInteger("SymModelPref.PlaneMode", (int)SymmetricPlaneMode.WorldXZ), 0, 3);
        def.Parameters = def.Parameters with
        {
            PlaneMode = (SymmetricPlaneMode)rawMode,
            PlaneFollowsObject = Settings.GetBool("SymModelPref.PlaneFollowsObject", def.Parameters.PlaneFollowsObject)
        };
    }

    /// <summary>
    /// Persists reusable FreeformSymmetricModeling preferences across sessions.
    /// </summary>
    public void SaveSymmetricModelingUserPreferences(SymmetricModelingDefinition def, bool isEditMode)
    {
        if (def is null)
            return;

        Settings.SetBool("SymModelPref.CreateHistory", def.CreateHistory);
        Settings.SetBool("SymModelPref.ShowSymmetryPlane", def.ShowSymmetryPlane);
        Settings.SetBool("SymModelPref.ShowControlHull", def.ShowControlHull);
        Settings.SetBool("SymModelPref.ShowOriginalGhost", def.ShowOriginalGhost);

        if (isEditMode)
            return;

        if (def.Parameters.PlaneMode is SymmetricPlaneMode.WorldXZ
            or SymmetricPlaneMode.WorldYZ
            or SymmetricPlaneMode.WorldXY
            or SymmetricPlaneMode.CPlane)
        {
            Settings.SetInteger("SymModelPref.PlaneMode", (int)def.Parameters.PlaneMode);
        }
        Settings.SetBool("SymModelPref.PlaneFollowsObject", def.Parameters.PlaneFollowsObject);
    }

    private static FilletSectionType SanitizeFilletSectionType(int raw) =>
        Enum.IsDefined(typeof(FilletSectionType), raw)
            ? (FilletSectionType)raw
            : FilletSectionType.G2Curvature;

    private static EdgeAlignMode SanitizeFilletFlowMode(int raw) => (EdgeAlignMode)raw switch
    {
        EdgeAlignMode.Default => EdgeAlignMode.Default,
        EdgeAlignMode.Edge => EdgeAlignMode.Edge,
        EdgeAlignMode.ConnectEnds => EdgeAlignMode.ConnectEnds,
        EdgeAlignMode.Extend => EdgeAlignMode.Extend,
        EdgeAlignMode.Perpendicular => EdgeAlignMode.Perpendicular,
        _ => EdgeAlignMode.Default
    };

    /// <summary>
    /// Applies persisted FreeformDraft user preferences to a newly created DraftDefinition,
    /// clamping <see cref="DraftType"/> to <see cref="DraftType.Draft"/> when input curves lack support surfaces.
    /// </summary>
    public void ApplyDraftUserPreferences(DraftDefinition def, bool allHaveSupportSurface)
    {
        if (def is null)
            return;

        def.AutoUpdateHistory = Settings.GetBool("DraftPref.AutoUpdateHistory", def.AutoUpdateHistory);
        def.ShowControlPolygon = Settings.GetBool("DraftPref.ShowControlPolygon", def.ShowControlPolygon);
        def.ShowPullVector = Settings.GetBool("DraftPref.ShowPullVector", def.ShowPullVector);
        def.DragUpdate = (DragUpdateMode)System.Math.Clamp(Settings.GetInteger("DraftPref.DragUpdate", (int)def.DragUpdate), 0, 2);
        def.DragSensitivity = System.Math.Clamp(Settings.GetDouble("DraftPref.DragSensitivity", def.DragSensitivity), 0.0, 100.0);

        if (!Settings.GetBool("DraftPref.HasSavedToolOptions", false))
        {
            if (!allHaveSupportSurface && def.Parameters.Type == DraftType.Normal)
                def.Parameters = def.Parameters with { Type = DraftType.Draft };
            return;
        }

        var p = def.Parameters;
        var savedType = (DraftType)System.Math.Clamp(Settings.GetInteger("DraftPref.Type", (int)p.Type), 0, 1);
        var effectiveType = allHaveSupportSurface ? savedType : DraftType.Draft;
        var pullMode = (AlignVectorMode)System.Math.Clamp(Settings.GetInteger("DraftPref.PullMode", (int)p.PullVector.Mode), 0, 5);
        if (pullMode == AlignVectorMode.Picked)
            pullMode = AlignVectorMode.Z;

        var savedCrownMode = (CrownMode)System.Math.Clamp(Settings.GetInteger("DraftPref.CrownMode", (int)p.CrownMode), 0, 2);
        double maxCrown = savedCrownMode == CrownMode.Absolute ? 50.0 : 0.50;

        def.Parameters = p with
        {
            Type = effectiveType,
            AngleMode = (DraftAngleMode)System.Math.Clamp(Settings.GetInteger("DraftPref.AngleMode", (int)p.AngleMode), 0, 1),
            PullVector = p.PullVector with
            {
                Mode = pullMode,
                RespectCPlane = Settings.GetBool("DraftPref.PullRespectCPlane", p.PullVector.RespectCPlane)
            },
            Length = System.Math.Max(1e-4, Settings.GetDouble("DraftPref.Length", p.Length)),
            AngleDegrees = Settings.GetDouble("DraftPref.AngleDegrees", p.AngleDegrees),
            DoubleSided = Settings.GetBool("DraftPref.DoubleSided", p.DoubleSided),
            DoubleSidedSingleSurface = Settings.GetBool("DraftPref.DoubleSidedSingleSurface", p.DoubleSidedSingleSurface),
            IntersectFlanges = Settings.GetBool("DraftPref.IntersectFlanges", p.IntersectFlanges),
            TrimConvert = Settings.GetBool("DraftPref.TrimConvert", p.TrimConvert),
            OutputType = (BlendOutputType)System.Math.Clamp(Settings.GetInteger("DraftPref.OutputType", (int)p.OutputType), 0, 1),
            BezierSurfaces = Settings.GetBool("DraftPref.BezierSurfaces", p.BezierSurfaces),
            ExplicitControl = Settings.GetBool("DraftPref.ExplicitControl", p.ExplicitControl),
            UDegree = System.Math.Clamp(Settings.GetInteger("DraftPref.UDegree", p.UDegree), 1, 9),
            USpans = System.Math.Clamp(
                Settings.TryGetInteger("DraftPref.USpans", out int savedDraftUSpans)
                    ? savedDraftUSpans
                    : Settings.GetInteger("DraftPref.MaxSpans", p.USpans),
                1, SingleSpanBlendSolver.MaxExplicitSpans),
            CrownMode = savedCrownMode,
            Crown = System.Math.Clamp(Settings.GetDouble("DraftPref.Crown", p.Crown), 0.0, maxCrown),
            FlipCrown = Settings.GetBool("DraftPref.FlipCrown", p.FlipCrown),
            CrownShape = System.Math.Clamp(Settings.GetDouble("DraftPref.CrownShape", p.CrownShape), 0.20, 2.00),
            CrownPosition = System.Math.Clamp(Settings.GetDouble("DraftPref.CrownPosition", p.CrownPosition), -1.0, 1.0)
        };
    }

    /// <summary>
    /// Persists only FreeformDraft Control Options preferences (used during Query Edit commit).
    /// </summary>
    public void SaveDraftControlOptionsPreferences(DraftDefinition def)
    {
        if (def is null)
            return;

        Settings.SetBool("DraftPref.AutoUpdateHistory", def.AutoUpdateHistory);
        Settings.SetBool("DraftPref.ShowControlPolygon", def.ShowControlPolygon);
        Settings.SetBool("DraftPref.ShowPullVector", def.ShowPullVector);
        Settings.SetInteger("DraftPref.DragUpdate", (int)def.DragUpdate);
        Settings.SetDouble("DraftPref.DragSensitivity", System.Math.Clamp(def.DragSensitivity, 0.0, 100.0));
    }

    /// <summary>
    /// Saves reusable FreeformDraft tool options and Control Options preferences across sessions.
    /// </summary>
    public void SaveDraftUserPreferences(
        DraftDefinition def,
        bool markToolOptionsSaved = true,
        bool allHaveSupportSurface = true,
        bool isMultiSegmentInput = false)
    {
        if (def is null)
            return;

        Settings.SetBool("DraftPref.HasSavedToolOptions", markToolOptionsSaved);
        SaveDraftControlOptionsPreferences(def);

        var p = def.Parameters;
        if (allHaveSupportSurface)
            Settings.SetInteger("DraftPref.Type", (int)p.Type);
        Settings.SetInteger("DraftPref.AngleMode", (int)p.AngleMode);
        if (p.PullVector.Mode != AlignVectorMode.Picked)
            Settings.SetInteger("DraftPref.PullMode", (int)p.PullVector.Mode);
        Settings.SetBool("DraftPref.PullRespectCPlane", p.PullVector.RespectCPlane);
        Settings.SetDouble("DraftPref.Length", p.EffectiveLength);
        Settings.SetDouble("DraftPref.AngleDegrees", p.EffectiveAngleDegrees);
        Settings.SetBool("DraftPref.DoubleSided", p.DoubleSided);
        Settings.SetBool("DraftPref.DoubleSidedSingleSurface", p.DoubleSidedSingleSurface);
        Settings.SetBool("DraftPref.IntersectFlanges", p.IntersectFlanges);
        Settings.SetBool("DraftPref.TrimConvert", p.TrimConvert);
        // Do not overwrite the single-curve OutputType default when committing an auto-switched multi-segment draft.
        if (!isMultiSegmentInput || !markToolOptionsSaved)
            Settings.SetInteger("DraftPref.OutputType", (int)p.OutputType);
        Settings.SetBool("DraftPref.BezierSurfaces", p.BezierSurfaces);
        Settings.SetBool("DraftPref.ExplicitControl", p.ExplicitControl);
        Settings.SetInteger("DraftPref.UDegree", p.EffectiveUDegree);
        Settings.SetInteger("DraftPref.USpans", p.EffectiveUSpans);
        Settings.SetInteger("DraftPref.MaxSpans", p.EffectiveUSpans);
        Settings.SetInteger("DraftPref.CrownMode", (int)p.CrownMode);
        Settings.SetDouble("DraftPref.Crown", p.EffectiveCrown);
        Settings.SetBool("DraftPref.FlipCrown", p.FlipCrown);
        Settings.SetDouble("DraftPref.CrownShape", p.EffectiveCrownShape);
        Settings.SetDouble("DraftPref.CrownPosition", p.EffectiveCrownPosition);
    }

    /// <summary>
    /// Resets FreeformDraft tool options preferences back to factory defaults.
    /// </summary>
    public void ResetDraftUserPreferences()
    {
        var defaults = new DraftDefinition();
        SaveDraftUserPreferences(defaults, markToolOptionsSaved: false, allHaveSupportSurface: true);
    }

    /// <summary>
    /// Reads persisted UI and output preferences for FreeformTrimConvert.
    /// </summary>
    public TrimConvertParameters ReadTrimConvertPreferences()
    {
        return new TrimConvertParameters
        {
            HullMode = (TrimConvertHullMode)System.Math.Clamp(
                Settings.GetInteger("TrimConvertPref.HullMode", (int)TrimConvertHullMode.Smooth), 0, 2),
            KeepOriginals = Settings.GetBool("TrimConvertPref.KeepOriginals", false),
            ShowControlPolygon = Settings.GetBool("TrimConvertPref.ShowControlPolygon", true),
            ShowSurfaceDeviation = Settings.GetBool("TrimConvertPref.ShowSurfaceDeviation", true),
            ShowEdgeDeviations = Settings.GetBool("TrimConvertPref.ShowEdgeDeviations", true),
            ShowUVDirection = Settings.GetBool("TrimConvertPref.ShowUVDirection", true)
        };
    }

    /// <summary>
    /// Persists UI and output preferences for FreeformTrimConvert across sessions.
    /// </summary>
    public void SaveTrimConvertPreferences(TrimConvertParameters p)
    {
        if (p is null)
            return;

        Settings.SetInteger("TrimConvertPref.HullMode", (int)p.HullMode);
        Settings.SetBool("TrimConvertPref.KeepOriginals", p.KeepOriginals);
        Settings.SetBool("TrimConvertPref.ShowControlPolygon", p.ShowControlPolygon);
        Settings.SetBool("TrimConvertPref.ShowSurfaceDeviation", p.ShowSurfaceDeviation);
        Settings.SetBool("TrimConvertPref.ShowEdgeDeviations", p.ShowEdgeDeviations);
        Settings.SetBool("TrimConvertPref.ShowUVDirection", p.ShowUVDirection);
    }

    /// <summary>
    /// Reads persisted tool and display preferences for FreeformSmooth.
    /// Undo and TargetScope are intentionally not persisted across sessions.
    /// </summary>
    public SmoothParameters ReadSmoothPreferences()
    {
        return new SmoothParameters
        {
            SmoothU = Settings.GetBool("SmoothPref.SmoothU", true),
            SmoothV = Settings.GetBool("SmoothPref.SmoothV", true),
            SmoothingFactor = System.Math.Clamp(
                Settings.GetDouble("SmoothPref.SmoothingFactor", SmoothParameters.DefaultSmoothingFactor),
                SmoothParameters.MinSmoothingFactor,
                SmoothParameters.MaxSmoothingFactor),
            FixedEdges = Settings.GetBool("SmoothPref.FixedEdges", true),
            BoundaryProtection = (SmoothBoundaryProtection)System.Math.Clamp(
                Settings.GetInteger("SmoothPref.BoundaryProtection", (int)SmoothBoundaryProtection.G0), 0, 2),
            EdgeInfluence = System.Math.Clamp(
                Settings.GetDouble("SmoothPref.EdgeInfluence", SmoothParameters.DefaultEdgeInfluence),
                SmoothParameters.MinEdgeInfluence,
                SmoothParameters.MaxEdgeInfluence),
            ProxyDisplay = Settings.GetBool("SmoothPref.ProxyDisplay", true),
            CheckDeviation = Settings.GetBool("SmoothPref.CheckDeviation", false),
            KeepOriginals = Settings.GetBool("SmoothPref.KeepOriginals", false)
        };
    }

    /// <summary>
    /// Persists tool and display preferences for FreeformSmooth across sessions.
    /// Undo and TargetScope are intentionally excluded so each session starts cleanly.
    /// </summary>
    public void SaveSmoothPreferences(SmoothParameters p)
    {
        if (p is null)
            return;

        Settings.SetBool("SmoothPref.SmoothU", p.SmoothU);
        Settings.SetBool("SmoothPref.SmoothV", p.SmoothV);
        Settings.SetDouble("SmoothPref.SmoothingFactor", p.EffectiveSmoothingFactor);
        Settings.SetBool("SmoothPref.FixedEdges", p.FixedEdges);
        Settings.SetInteger("SmoothPref.BoundaryProtection", (int)p.BoundaryProtection);
        Settings.SetDouble("SmoothPref.EdgeInfluence", p.EffectiveEdgeInfluence);
        Settings.SetBool("SmoothPref.ProxyDisplay", p.ProxyDisplay);
        Settings.SetBool("SmoothPref.CheckDeviation", p.CheckDeviation);
        Settings.SetBool("SmoothPref.KeepOriginals", p.KeepOriginals);
    }

    /// <summary>
    /// Applies persisted Freeform Rail Control Options and tool defaults to a newly created RailDefinition.
    /// </summary>
    public void ApplyRailUserPreferences(RailDefinition def, bool[]? slotHasSurface = null)
    {
        if (def is null)
            return;

        def.AutoUpdateHistory = Settings.GetBool("RailPref.AutoUpdateHistory", def.AutoUpdateHistory);
        def.ShowControlPolygon = Settings.GetBool("RailPref.ShowControlPolygon", def.ShowControlPolygon);
        def.ShowContinuityLabels = Settings.GetBool("RailPref.ShowContinuityLabels", def.ShowContinuityLabels);
        def.ShowDeviationComb = Settings.GetBool("RailPref.ShowDeviationComb", def.ShowDeviationComb);
        def.CombScale = System.Math.Clamp(Settings.GetDouble("RailPref.CombScale", def.CombScale), 0.0, 10.0);
        def.G2Metric = (G2MetricMode)System.Math.Clamp(Settings.GetInteger("RailPref.G2Metric", (int)def.G2Metric), 0, 1);
        def.DragUpdate = (DragUpdateMode)System.Math.Clamp(Settings.GetInteger("RailPref.DragUpdate", (int)def.DragUpdate), 0, 2);
        def.DragSensitivity = System.Math.Clamp(Settings.GetDouble("RailPref.DragSensitivity", def.DragSensitivity), 0.0, 100.0);

        if (!Settings.GetBool("RailPref.HasSavedOptions", false))
            return;

        var p = def.Parameters with
        {
            GenerationCount = System.Math.Clamp(Settings.GetInteger("RailPref.GenerationCount", def.Parameters.GenerationCount), 1, 3),
            RailCount = System.Math.Clamp(Settings.GetInteger("RailPref.RailCount", def.Parameters.RailCount), 1, 2),
            RebuildInteriorGens = Settings.GetBool("RailPref.RebuildInteriorGens", def.Parameters.RebuildInteriorGens),
            CurveSegments = Settings.GetBool("RailPref.CurveSegments", false)
        };

        for (int i = 0; i < 4; i++)
        {
            bool hasSurf = slotHasSurface is not null && i < slotHasSurface.Length
                ? slotHasSurface[i]
                : def.BoundaryHasSupportSurface(i);
            var existing = p.GetBoundary(i);
            var savedCont = (RailEdgeContinuity)System.Math.Clamp(
                Settings.GetInteger($"RailPref.Slot{i}Continuity", (int)existing.Continuity), 0, 3);
            var effCont = RailParameters.ResolveEffectiveContinuity(savedCont, isActive: true, hasSurf);

            p = p.WithBoundary(i, existing with
            {
                Continuity = effCont,
                Collinear = Settings.GetBool($"RailPref.Slot{i}Collinear", existing.Collinear),
                Rebuild = Settings.GetBool($"RailPref.Slot{i}Rebuild", existing.Rebuild)
            });
        }

        def.Parameters = p with
        {
            MonoSweepMode = (MonoRailSweepMode)System.Math.Clamp(Settings.GetInteger("RailPref.MonoSweepMode", (int)p.MonoSweepMode), 0, 1),
            FixedCurve = (RailFixedCurve)System.Math.Clamp(Settings.GetInteger("RailPref.FixedCurve", (int)p.FixedCurve), 0, 1),
            RotateXformDeg = System.Math.Clamp(Settings.GetDouble("RailPref.RotateXformDeg", p.RotateXformDeg), -3600.0, 3600.0),
            ScaleXform = System.Math.Clamp(Settings.GetDouble("RailPref.ScaleXform", p.ScaleXform), 0.05, 20.0),
            TransformControl = (BiRailTransformControl)System.Math.Clamp(Settings.GetInteger("RailPref.TransformControl", (int)p.TransformControl), 0, 1),
            GenBlendValue = System.Math.Clamp(Settings.GetDouble("RailPref.GenBlendValue", p.GenBlendValue), 0.0, 1.0),
            FairingWeight = System.Math.Clamp(Settings.GetDouble("RailPref.FairingWeight", p.FairingWeight), 0.0, 1.0),
            ExplicitControl = Settings.GetBool("RailPref.ExplicitControl", false),
            MaxNewSpans = System.Math.Clamp(Settings.GetInteger("RailPref.MaxNewSpans", p.MaxNewSpans), 0, RailSolver.MaxAutoNewSpansLimit),
            InsertAtMidpoint = Settings.GetBool("RailPref.InsertAtMidpoint", p.InsertAtMidpoint),
            ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(
                Settings.GetInteger("RailPref.ContinuityCheck", (int)p.ContinuityCheck), 0, 3)
        };
    }

    public void SaveRailControlOptionsPreferences(RailDefinition def)
    {
        if (def is null)
            return;

        Settings.SetBool("RailPref.AutoUpdateHistory", def.AutoUpdateHistory);
        Settings.SetBool("RailPref.ShowControlPolygon", def.ShowControlPolygon);
        Settings.SetBool("RailPref.ShowContinuityLabels", def.ShowContinuityLabels);
        Settings.SetBool("RailPref.ShowDeviationComb", def.ShowDeviationComb);
        Settings.SetDouble("RailPref.CombScale", System.Math.Clamp(def.CombScale, 0.0, 10.0));
        Settings.SetInteger("RailPref.G2Metric", (int)def.G2Metric);
        Settings.SetInteger("RailPref.DragUpdate", (int)def.DragUpdate);
        Settings.SetDouble("RailPref.DragSensitivity", System.Math.Clamp(def.DragSensitivity, 0.0, 100.0));
    }

    public void SaveRailUserPreferences(
        RailDefinition def,
        bool markToolOptionsSaved = true,
        bool[]? slotHasSurface = null)
    {
        if (def is null)
            return;

        Settings.SetBool("RailPref.HasSavedOptions", markToolOptionsSaved);
        SaveRailControlOptionsPreferences(def);

        var p = def.Parameters;
        Settings.SetInteger("RailPref.GenerationCount", System.Math.Min(p.EffectiveGenerationCount, 3));
        Settings.SetInteger("RailPref.RailCount", p.EffectiveRailCount);
        Settings.SetBool("RailPref.RebuildInteriorGens", p.RebuildInteriorGens);
        Settings.SetBool("RailPref.CurveSegments", p.CurveSegments);

        for (int i = 0; i < 4; i++)
        {
            bool hasSurf = slotHasSurface is null || (i < slotHasSurface.Length && slotHasSurface[i]);
            var b = p.GetBoundary(i);
            if ((p.IsBoundaryActive(i) && hasSurf) || !markToolOptionsSaved)
                Settings.SetInteger($"RailPref.Slot{i}Continuity", (int)b.Continuity);
            if (p.IsBoundaryActive(i) || !markToolOptionsSaved)
            {
                Settings.SetBool($"RailPref.Slot{i}Collinear", b.Collinear);
                Settings.SetBool($"RailPref.Slot{i}Rebuild", b.Rebuild);
            }
        }

        Settings.SetInteger("RailPref.MonoSweepMode", (int)p.MonoSweepMode);
        Settings.SetInteger("RailPref.FixedCurve", (int)p.FixedCurve);
        Settings.SetDouble("RailPref.RotateXformDeg", System.Math.Clamp(p.RotateXformDeg, -3600.0, 3600.0));
        Settings.SetDouble("RailPref.ScaleXform", System.Math.Clamp(p.ScaleXform, 0.05, 20.0));
        Settings.SetInteger("RailPref.TransformControl", (int)p.TransformControl);
        Settings.SetDouble("RailPref.GenBlendValue", System.Math.Clamp(p.GenBlendValue, 0.0, 1.0));
        Settings.SetDouble("RailPref.FairingWeight", System.Math.Clamp(p.FairingWeight, 0.0, 1.0));
        Settings.SetBool("RailPref.ExplicitControl", p.ExplicitControl);
        Settings.SetInteger("RailPref.MaxNewSpans", System.Math.Clamp(p.MaxNewSpans, 0, RailSolver.MaxAutoNewSpansLimit));
        Settings.SetBool("RailPref.InsertAtMidpoint", p.InsertAtMidpoint);
        Settings.SetInteger("RailPref.ContinuityCheck", (int)p.ContinuityCheck);
    }

    /// <summary>
    /// Applies persisted FreeformAcceleratedSurface Control Options and tool defaults to a newly created definition.
    /// Defaults TrimType to Off and respects canFlipLengthSide when clamping negative Length values.
    /// </summary>
    public void ApplyAcceleratedSurfaceUserPreferences(AcceleratedSurfaceDefinition def, bool canFlipLengthSide)
    {
        if (def is null)
            return;

        def.AutoUpdateHistory = Settings.GetBool("AccSrfPref.AutoUpdateHistory", def.AutoUpdateHistory);
        def.ShowControlPolygon = Settings.GetBool("AccSrfPref.ShowControlPolygon", def.ShowControlPolygon);
        def.DragUpdate = (DragUpdateMode)System.Math.Clamp(Settings.GetInteger("AccSrfPref.DragUpdate", (int)def.DragUpdate), 0, 2);
        def.DragSensitivity = System.Math.Clamp(Settings.GetDouble("AccSrfPref.DragSensitivity", def.DragSensitivity), 0.0, 100.0);
        def.TrimType = (AcceleratedTrimType)System.Math.Clamp(Settings.GetInteger("AccSrfPref.TrimType", (int)AcceleratedTrimType.Off), 0, 2);

        if (!Settings.GetBool("AccSrfPref.HasSavedOptions", false))
            return;

        var p = def.Parameters;
        double savedLen = Settings.GetDouble("AccSrfPref.Length", p.Length);
        if (!canFlipLengthSide)
            savedLen = System.Math.Max(0.1, System.Math.Abs(savedLen));

        var savedCont = (ContinuityOrder)System.Math.Clamp(Settings.GetInteger("AccSrfPref.Continuity", (int)p.Continuity), (int)ContinuityOrder.G1, (int)ContinuityOrder.G3);
        def.Parameters = p with
        {
            Length = savedLen,
            NormalDistance = System.Math.Clamp(Settings.GetDouble("AccSrfPref.NormalDistance", p.NormalDistance), -100000.0, 100000.0),
            Continuity = savedCont,
            FormFactor = System.Math.Clamp(Settings.GetDouble("AccSrfPref.FormFactor", p.FormFactor), 0.10, 2.00),
            StartFlow = (AcceleratedFlowMode)System.Math.Clamp(Settings.GetInteger("AccSrfPref.StartFlow", (int)p.StartFlow), 0, 2),
            EndFlow = (AcceleratedFlowMode)System.Math.Clamp(Settings.GetInteger("AccSrfPref.EndFlow", (int)p.EndFlow), 0, 2),
            OutputType = (BlendOutputType)System.Math.Clamp(Settings.GetInteger("AccSrfPref.OutputType", (int)p.OutputType), 0, 1),
            BezierSurfaces = Settings.GetBool("AccSrfPref.BezierSurfaces", p.BezierSurfaces),
            ExplicitControl = Settings.GetBool("AccSrfPref.ExplicitControl", p.ExplicitControl),
            UDegree = System.Math.Clamp(Settings.GetInteger("AccSrfPref.UDegree", p.UDegree), 1, 9),
            USpans = System.Math.Clamp(Settings.GetInteger("AccSrfPref.USpans", p.USpans), 1, 32),
            VDegree = System.Math.Clamp(Settings.GetInteger("AccSrfPref.VDegree", p.VDegree), 2, 9),
            VSpans = System.Math.Clamp(Settings.GetInteger("AccSrfPref.VSpans", p.VSpans), 1, 16)
        };
    }

    /// <summary>
    /// Persists reusable FreeformAcceleratedSurface tool options and Control Options preferences across sessions.
    /// </summary>
    public void SaveAcceleratedSurfaceUserPreferences(AcceleratedSurfaceDefinition def)
    {
        if (def is null)
            return;

        Settings.SetBool("AccSrfPref.HasSavedOptions", true);
        Settings.SetBool("AccSrfPref.AutoUpdateHistory", def.AutoUpdateHistory);
        Settings.SetBool("AccSrfPref.ShowControlPolygon", def.ShowControlPolygon);
        Settings.SetInteger("AccSrfPref.DragUpdate", (int)def.DragUpdate);
        Settings.SetDouble("AccSrfPref.DragSensitivity", System.Math.Clamp(def.DragSensitivity, 0.0, 100.0));
        Settings.SetInteger("AccSrfPref.TrimType", (int)def.TrimType);

        var p = def.Parameters;
        Settings.SetDouble("AccSrfPref.Length", p.Length);
        Settings.SetDouble("AccSrfPref.NormalDistance", p.NormalDistance);
        Settings.SetInteger("AccSrfPref.Continuity", (int)p.Continuity);
        Settings.SetDouble("AccSrfPref.FormFactor", p.EffectiveFormFactor);
        Settings.SetInteger("AccSrfPref.StartFlow", (int)p.StartFlow);
        Settings.SetInteger("AccSrfPref.EndFlow", (int)p.EndFlow);
        Settings.SetInteger("AccSrfPref.OutputType", (int)p.OutputType);
        Settings.SetBool("AccSrfPref.BezierSurfaces", p.BezierSurfaces);
        Settings.SetBool("AccSrfPref.ExplicitControl", p.ExplicitControl);
        Settings.SetInteger("AccSrfPref.UDegree", p.EffectiveUDegree);
        Settings.SetInteger("AccSrfPref.USpans", p.EffectiveUSpans);
        Settings.SetInteger("AccSrfPref.VDegree", p.EffectiveVDegree);
        Settings.SetInteger("AccSrfPref.VSpans", p.EffectiveVSpans);
    }
}
