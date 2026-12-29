using System;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using Rhino.UI;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact Alias-style modeless Control Window for Freeform Curve Blend
/// with always-live preview, WPF focus/dropdown safety, 40ms slider settle guard,
/// multi-monitor screen clamping, and pinned diagnostics &amp; action footer.
/// </summary>
public sealed class FreeformCurveBlendDialog : Form
{
    private const int BaseClientWidth = 316;
    private const int BaseClientHeight = 474;
    private const int CompactControlHeight = 21;
    private const int CompactButtonHeight = 22;
    private const double SliderScale = 1000.0;

    private static readonly Font UiFont = SystemFonts.Default(8f);
    private static readonly Font UiBoldFont = SystemFonts.Bold(8f);
    private static readonly Font SectionFont = SystemFonts.Bold(7.5f);
    private static readonly Font DiagFont = SystemFonts.Default(7.5f);

    private bool _suppressEvents;
    private bool _hasShown;
    private bool _windowFocused;
    private bool _preSelectionMode;
    private bool _side1HasSurface;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _applyBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;

        if (active)
        {
            UpdateAnchorCapabilities(side1HasSurface: true, side2HasSurface: true, supportsRebuild: true);
            _statusLabel.TextColor = FreeformBlend.Rhino.Shared.ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select Side 1 curve or surface edge";
            _diagnosticsLabel.TextColor = FreeformBlend.Rhino.Shared.ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = FreeformBlend.Rhino.Shared.ControlWindowPrimitives.PreSelectionHintText;
        }
        else
        {
            _statusLabel.TextColor = SystemColors.ControlText;
            _diagnosticsLabel.TextColor = SystemColors.ControlText;
        }
    }

    public void SetPreSelectionPrompt(string prompt)
    {
        if (!_preSelectionMode)
            return;

        _statusLabel.TextColor = FreeformBlend.Rhino.Shared.ControlWindowPrimitives.PreSelectionStatusColor;
        _statusLabel.Text = prompt;
        _diagnosticsLabel.Text = FreeformBlend.Rhino.Shared.ControlWindowPrimitives.PreSelectionHintText;
    }

    public void UpdateAnchorCapabilities(bool side1HasSurface, bool side2HasSurface, bool supportsRebuild)
    {
        bool prev = _suppressEvents;
        _suppressEvents = true;
        var p = _definition.Parameters;
        RefreshAlignmentDropDownIfNeeded(_side1Align, ref _side1HasSurface, side1HasSurface);
        RefreshAlignmentDropDownIfNeeded(_side2Align, ref _side2HasSurface, side2HasSurface);
        _side1Align.SelectedIndex = AlignmentEnumToIndex(p.Side1Alignment, _side1HasSurface);
        _side2Align.SelectedIndex = AlignmentEnumToIndex(p.Side2Alignment, _side2HasSurface);
        _rebuildCheck.Enabled = supportsRebuild;
        _rebuildCheck.Checked = supportsRebuild && p.Rebuild;
        _rebuildCheck.ToolTip = supportsRebuild
            ? "Rebuild trimmed edge / COS / isoparm input curves to degree 5 before differential sampling"
            : "Available only for trimmed edges, curves-on-surface, or surface isoparms";
        _suppressEvents = prev;
    }

    public CurveBlendDefinition GetCurrentDefinitionSnapshot()
    {
        SyncDefinitionFromControls();
        return _definition.Clone();
    }
    private bool _side2HasSurface;
    private Point? _initialTargetLocation;
    private Point? _lastValidLocation;
    private CurveBlendDefinition _definition;

    // Side 1 controls
    private readonly DropDown _side1Cont = CreateContinuityDropDown();
    private readonly DropDown _side1Align = CreateCompactDropDown();
    private readonly CheckBox _planarCheck = CreateCheckBox(
        "Planar",
        "Constrain the blend curve to the plane defined by Side 1 tangent and Side 2 point");

    // Side 2 controls
    private readonly DropDown _side2Cont = CreateContinuityDropDown();
    private readonly DropDown _side2Align = CreateCompactDropDown();
    private readonly CheckBox _closestPointCheck = CreateCheckBox(
        "Closest Point",
        "Automatically lock Side 2 blend point to the closest point from Side 1");

    // Blend Control (Form Factor / Shape)
    private readonly DropDown _blendControl = CreateCompactDropDown("Form Factor", "Shape");
    private readonly Panel _formFactorPanel = new();
    private readonly Panel _shapePanel = new();

    private readonly Slider _formFactorSlider = CreateSmoothSlider(100, 2000, 100);
    private readonly NumericStepper _formFactorNum = CreateStepper(0.1, 2.0, 0.05, 4, 68, "Form Factor [0.1, 2.0]");

    private readonly CheckBox _lockShapeCheck = CreateCheckBox(
        "Lock Shape Controls",
        "Synchronize Side 1 Shape and Side 2 Shape");
    private readonly Slider _side1ShapeSlider = CreateSmoothSlider(100, 2500, 100);
    private readonly NumericStepper _side1ShapeNum = CreateStepper(0.05, 5.0, 0.05, 4, 68, "Side 1 Shape [0.05, 5.0]");
    private readonly Slider _side2ShapeSlider = CreateSmoothSlider(100, 2500, 100);
    private readonly NumericStepper _side2ShapeNum = CreateStepper(0.05, 5.0, 0.05, 4, 68, "Side 2 Shape [0.05, 5.0]");

    // Rebuild
    private readonly CheckBox _rebuildCheck = CreateCheckBox(
        "Rebuild",
        "Rebuild trimmed edge / COS / isoparm input curves to degree 5 before differential sampling");

    // Control options (collapsible Expander, expanded by default)
    private readonly CheckBox _showCvHullCheck = CreateCheckBox(
        "Show CV Hull",
        "Display control polygon and control vertices in the viewport");
    private readonly CheckBox _createHistoryCheck = CreateCheckBox(
        "Create History",
        "Automatically update the blend curve when parent curves or surfaces are edited");

    // Pinned Footer Status & Buttons
    private readonly Label _statusLabel = new() { Font = UiBoldFont };
    private readonly Label _diagnosticsLabel = new() { Font = DiagFont, Wrap = WrapMode.Word, Height = 30 };
    private readonly Button _undoBtn = CreateButton("↶", 26, "Undo parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = CreateButton("↷", 26, "Redo parameter change (Ctrl+Y)");
    private readonly Button _defaultsBtn = CreateButton("Defaults", 56, "Reset curve blend preferences and parameters to defaults");
    private readonly Button _cancelBtn = CreateButton("Cancel", 54);
    private readonly Button _applyBtn = CreateButton("Build", 60);
    private readonly DropDown[] _allDropDowns;

    // Reliable release detector for WPF Sliders (whose internal Thumb can swallow Eto MouseUp).
    private readonly UITimer _sliderSettleTimer = new() { Interval = 0.04 };
    private bool _sliderDragActive;

    public event Action<CurveBlendDefinition>? ParametersChanged;
    public event Action<CurveBlendDefinition>? SliderDragging;
    public event Action? SliderDragCompleted;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetDefaultsRequested;
    public event Action? ApplyRequested;
    public event Action? CancelRequested;

    /// <summary>
    /// Dynamically checks both Eto focus state and native WPF window/popup activity (including open DropDown popups)
    /// so keyboard input inside the dialog or any dropdown menu never leaks to Rhino's viewport keyboard hook.
    /// </summary>
    public bool IsWindowFocused => _windowFocused || IsWpfWindowOrPopupActive();

    public FreeformCurveBlendDialog(CurveBlendDefinition initialDefinition, bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        _side1HasSurface = _definition.Side1Anchor.HasSurface;
        _side2HasSurface = _definition.Side2Anchor.HasSurface;
        PopulateAlignmentDropDown(_side1Align, _side1HasSurface);
        PopulateAlignmentDropDown(_side2Align, _side2HasSurface);

        _allDropDowns =
        [
            _side1Cont,
            _side1Align,
            _side2Cont,
            _side2Align,
            _blendControl
        ];

        Title = isEditMode ? "Freeform Curve Blend (Edit)" : "Freeform Curve Blend Control";
        Owner = RhinoEtoApp.MainWindow;
        Topmost = false;
        Resizable = false;
        Minimizable = false;
        Maximizable = false;
        ShowInTaskbar = false;
        Padding = new Padding(6, 5, 6, 6);

        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;
        _applyBtn.Text = isEditMode ? "Update" : "Build";

        BuildLayout();
        WireEvents();
        SyncFromDefinition(_definition);
        ApplyAdaptiveSizeAndLocation();
    }

    private void BuildLayout()
    {
        const int labelW = 92;

        _formFactorPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(0, 1, 0, 1),
            Items =
            {
                MakeSliderRow("Form Factor", _formFactorSlider, _formFactorNum, labelWidth: 74)
            }
        };

        _shapePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(0, 1, 0, 1),
            Items =
            {
                _lockShapeCheck,
                MakeSliderRow("Side 1 Shape", _side1ShapeSlider, _side1ShapeNum, labelWidth: 74),
                MakeSliderRow("Side 2 Shape", _side2ShapeSlider, _side2ShapeNum, labelWidth: 74)
            }
        };

        var controlOptionsContent = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 4,
            Padding = new Padding(10, 4, 2, 2),
            Items =
            {
                _showCvHullCheck,
                _createHistoryCheck
            }
        };

        var controlOptionsExpander = new Expander
        {
            Header = new Label
            {
                Text = "Control options",
                Font = SectionFont,
                TextColor = new Color(SystemColors.ControlText, 0.80f)
            },
            Expanded = true,
            Content = controlOptionsContent
        };
        ApplyCompactWpfFont(controlOptionsExpander, 10.67);

        var mainStack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 5,
            Padding = new Padding(4, 3, 4, 4),
            Items =
            {
                MakeLabeledRow("Side 1 Continuity", _side1Cont, labelW),
                MakeLabeledRow("Side 1 Alignment", _side1Align, labelW),
                _planarCheck,
                MakeDivider(),
                MakeLabeledRow("Side 2 Continuity", _side2Cont, labelW),
                MakeLabeledRow("Side 2 Alignment", _side2Align, labelW),
                _closestPointCheck,
                MakeDivider(),
                MakeLabeledRow("Blend Control", _blendControl, labelW),
                _formFactorPanel,
                _shapePanel,
                MakeDivider(),
                _rebuildCheck,
                MakeDivider(),
                controlOptionsExpander
            }
        };

        var scroll = new Scrollable
        {
            Content = mainStack,
            Border = BorderType.None,
            ExpandContentWidth = true
        };
        DisableHorizontalScrollBar(scroll);

        _undoBtn.Click += (_, _) =>
        {
            StopSliderTimer();
            UndoRequested?.Invoke();
        };
        _redoBtn.Click += (_, _) =>
        {
            StopSliderTimer();
            RedoRequested?.Invoke();
        };
        _defaultsBtn.Click += (_, _) =>
        {
            StopSliderTimer();
            ResetDefaultsRequested?.Invoke();
        };
        _cancelBtn.Click += (_, _) =>
        {
            StopSliderTimer();
            CancelRequested?.Invoke();
        };
        _applyBtn.Click += (_, _) =>
        {
            StopSliderTimer();
            ApplyRequested?.Invoke();
        };

        var buttonBar = new TableLayout
        {
            Spacing = new Size(3, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_undoBtn, false),
                    new TableCell(_redoBtn, false),
                    new TableCell(_defaultsBtn, false),
                    new TableCell(null, true),
                    new TableCell(_cancelBtn, false),
                    new TableCell(_applyBtn, false))
            }
        };

        var footer = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 2,
            Padding = new Padding(1, 2, 1, 0),
            Items =
            {
                MakeDivider(),
                _statusLabel,
                _diagnosticsLabel,
                buttonBar
            }
        };

        Content = new TableLayout
        {
            Spacing = new Size(0, 3),
            Rows =
            {
                new TableRow(new TableCell(scroll, true)) { ScaleHeight = true },
                new TableRow(new TableCell(footer, true)) { ScaleHeight = false }
            }
        };
    }

    private void WireEvents()
    {
        _side1Cont.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalState();
            EmitChanged();
        };
        _side2Cont.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalState();
            EmitChanged();
        };

        _side1Align.SelectedIndexChanged += (_, _) => EmitChanged();
        _side2Align.SelectedIndexChanged += (_, _) => EmitChanged();
        _planarCheck.CheckedChanged += (_, _) => EmitChanged();
        _closestPointCheck.CheckedChanged += (_, _) => EmitChanged();

        _blendControl.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalState();
            EmitChanged();
        };

        BindSliderAndStepper(_formFactorSlider, _formFactorNum, SliderScale, null);

        _lockShapeCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_lockShapeCheck.Checked == true)
            {
                _suppressEvents = true;
                _side2ShapeNum.Value = _side1ShapeNum.Value;
                _side2ShapeSlider.Value = _side1ShapeSlider.Value;
                _suppressEvents = false;
            }
            EmitChanged();
        };

        BindSliderAndStepper(_side1ShapeSlider, _side1ShapeNum, SliderScale, () =>
        {
            if (_lockShapeCheck.Enabled && _lockShapeCheck.Checked == true)
            {
                _side2ShapeNum.Value = _side1ShapeNum.Value;
                _side2ShapeSlider.Value = _side1ShapeSlider.Value;
            }
        });

        BindSliderAndStepper(_side2ShapeSlider, _side2ShapeNum, SliderScale, () =>
        {
            if (_lockShapeCheck.Enabled && _lockShapeCheck.Checked == true)
            {
                _side1ShapeNum.Value = _side2ShapeNum.Value;
                _side1ShapeSlider.Value = _side2ShapeSlider.Value;
            }
        });

        _rebuildCheck.CheckedChanged += (_, _) => EmitChanged();
        _showCvHullCheck.CheckedChanged += (_, _) => EmitChanged();
        _createHistoryCheck.CheckedChanged += (_, _) => EmitChanged();

        GotFocus += (_, _) => _windowFocused = true;
        LostFocus += (_, _) => _windowFocused = false;

        Shown += (_, _) =>
        {
            if (_initialTargetLocation.HasValue && Location != _initialTargetLocation.Value)
                Location = _initialTargetLocation.Value;
            _hasShown = true;
            if (Location.X > -10000 && Location.Y > -10000)
                _lastValidLocation = Location;
        };

        LocationChanged += (_, _) =>
        {
            if (!_hasShown) return;
            if (Location.X > -10000 && Location.Y > -10000)
                _lastValidLocation = Location;
        };

        Closing += (_, _) =>
        {
            var loc = (Location.X > -10000 && Location.Y > -10000) ? Location : _lastValidLocation;
            if (loc.HasValue)
                FreeformBlendPlugin.Instance?.SaveCurveDialogLocation(loc.Value.X, loc.Value.Y);
        };

        // Standard Rhino keyboard shortcuts inside the dialog without hijacking focused controls or open dropdowns.
        KeyDown += (_, e) =>
        {
            if (e.Control && e.Key == Keys.Z && !IsAnyNumericStepperFocused() && !IsAnyDropDownOpen())
            {
                e.Handled = true;
                StopSliderTimer();
                UndoRequested?.Invoke();
            }
            else if (e.Control && e.Key == Keys.Y && !IsAnyNumericStepperFocused() && !IsAnyDropDownOpen())
            {
                e.Handled = true;
                StopSliderTimer();
                RedoRequested?.Invoke();
            }
            else if (e.Key == Keys.Escape)
            {
                if (IsAnyDropDownOpen())
                    return;
                e.Handled = true;
                StopSliderTimer();
                CancelRequested?.Invoke();
            }
            else if (e.Key == Keys.Enter &&
                     !_preSelectionMode &&
                     !IsAnyNumericStepperFocused() &&
                     !IsAnyButtonFocused() &&
                     !IsAnyDropDownFocused() &&
                     !IsAnyDropDownOpen())
            {
                e.Handled = true;
                StopSliderTimer();
                ApplyRequested?.Invoke();
            }
            else if (e.Key == Keys.Space &&
                     !_preSelectionMode &&
                     !IsAnyNumericStepperFocused() &&
                     !IsSpaceConsumingControlFocused() &&
                     !IsAnyButtonFocused() &&
                     !IsAnyDropDownFocused() &&
                     !IsAnyDropDownOpen())
            {
                e.Handled = true;
                StopSliderTimer();
                ApplyRequested?.Invoke();
            }
        };

        _sliderSettleTimer.Elapsed += (_, _) =>
        {
            if (!_sliderDragActive)
            {
                _sliderSettleTimer.Stop();
                return;
            }

            if ((Mouse.Buttons & MouseButtons.Primary) == 0)
                CompleteSliderDrag();
        };

        Closed += (_, _) =>
        {
            _windowFocused = false;
            _sliderDragActive = false;
            _sliderSettleTimer.Stop();
            _sliderSettleTimer.Dispose();
        };
    }

    private void BindSliderAndStepper(Slider slider, NumericStepper stepper, double scale, Action? extraSync)
    {
        slider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            stepper.Value = System.Math.Clamp(slider.Value / scale, stepper.MinValue, stepper.MaxValue);
            extraSync?.Invoke();
            _suppressEvents = false;
            EmitSliderDragging();
        };

        slider.MouseUp += (_, _) => CompleteSliderDrag();

        stepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            slider.Value = (int)System.Math.Clamp(System.Math.Round(stepper.Value * scale), slider.MinValue, slider.MaxValue);
            extraSync?.Invoke();
            _suppressEvents = false;
            EmitChanged();
        };
    }

    private void EmitSliderDragging()
    {
        if (_suppressEvents)
            return;

        SyncDefinitionFromControls();
        _sliderDragActive = true;
        if (!_sliderSettleTimer.Started)
            _sliderSettleTimer.Start();
        SliderDragging?.Invoke(_definition.Clone());
    }

    private void StopSliderTimer()
    {
        _sliderDragActive = false;
        _sliderSettleTimer.Stop();
    }

    private void CompleteSliderDrag()
    {
        if (!_sliderDragActive)
            return;

        _sliderDragActive = false;
        _sliderSettleTimer.Stop();
        SyncDefinitionFromControls();
        SliderDragCompleted?.Invoke();
    }

    public void SyncFromDefinition(CurveBlendDefinition def)
    {
        _suppressEvents = true;
        _definition = def.Clone();
        var p = _definition.Parameters;

        bool side1HasSurface = _preSelectionMode || def.Side1Anchor.HasSurface;
        bool side2HasSurface = _preSelectionMode || def.Side2Anchor.HasSurface;
        bool supportsRebuild = _preSelectionMode || _definition.SupportsRebuild;

        RefreshAlignmentDropDownIfNeeded(_side1Align, ref _side1HasSurface, side1HasSurface);
        RefreshAlignmentDropDownIfNeeded(_side2Align, ref _side2HasSurface, side2HasSurface);

        _side1Cont.SelectedIndex = (int)p.Side1Continuity;
        _side2Cont.SelectedIndex = (int)p.Side2Continuity;
        _side1Align.SelectedIndex = AlignmentEnumToIndex(p.Side1Alignment, _side1HasSurface);
        _side2Align.SelectedIndex = AlignmentEnumToIndex(p.Side2Alignment, _side2HasSurface);

        _planarCheck.Checked = p.Planar;
        _closestPointCheck.Checked = p.ClosestPoint;

        _blendControl.SelectedIndex = p.EffectiveBlendControl == CurveBlendControlMode.FormFactor ? 0 : 1;

        _formFactorNum.Value = System.Math.Clamp(p.FormFactor, _formFactorNum.MinValue, _formFactorNum.MaxValue);
        _formFactorSlider.Value = (int)System.Math.Clamp(System.Math.Round(_formFactorNum.Value * SliderScale), _formFactorSlider.MinValue, _formFactorSlider.MaxValue);

        _lockShapeCheck.Checked = p.LockShapeControls;
        _side1ShapeNum.Value = System.Math.Clamp(p.Side1Shape, _side1ShapeNum.MinValue, _side1ShapeNum.MaxValue);
        _side1ShapeSlider.Value = (int)System.Math.Clamp(System.Math.Round(_side1ShapeNum.Value * SliderScale), _side1ShapeSlider.MinValue, _side1ShapeSlider.MaxValue);
        _side2ShapeNum.Value = System.Math.Clamp(p.Side2Shape, _side2ShapeNum.MinValue, _side2ShapeNum.MaxValue);
        _side2ShapeSlider.Value = (int)System.Math.Clamp(System.Math.Round(_side2ShapeNum.Value * SliderScale), _side2ShapeSlider.MinValue, _side2ShapeSlider.MaxValue);

        _rebuildCheck.Enabled = supportsRebuild;
        _rebuildCheck.Checked = supportsRebuild && p.Rebuild;
        _rebuildCheck.ToolTip = supportsRebuild
            ? "Rebuild trimmed edge / COS / isoparm input curves to degree 5 before differential sampling"
            : "Available only for trimmed edges, curves-on-surface, or surface isoparms";

        _showCvHullCheck.Checked = _definition.ShowControlPolygon;
        _createHistoryCheck.Checked = _definition.CreateHistory;

        UpdateConditionalState();
        _suppressEvents = false;
    }

    private void UpdateConditionalState()
    {
        var s1 = (ContinuityOrder)System.Math.Clamp(_side1Cont.SelectedIndex, 0, 3);
        var s2 = (ContinuityOrder)System.Math.Clamp(_side2Cont.SelectedIndex, 0, 3);

        bool bothG0 = s1 == ContinuityOrder.G0 && s2 == ContinuityOrder.G0;
        bool formFactorAllowed = s1 == s2 && s1 >= ContinuityOrder.G1;

        bool prevSuppress = _suppressEvents;
        _suppressEvents = true;
        if (!formFactorAllowed && _blendControl.SelectedIndex != 1)
            _blendControl.SelectedIndex = 1; // Force Shape when unequal or both G0
        _suppressEvents = prevSuppress;

        _blendControl.Enabled = formFactorAllowed;
        _blendControl.ToolTip = formFactorAllowed
            ? "Choose between symmetric Form Factor and independent Shape controls"
            : (bothG0
                ? "Blend Control is inactive when both sides are G0 Position"
                : "Form Factor is available only when Side 1 and Side 2 continuities are equal and >= G1");

        bool useFormFactor = formFactorAllowed && _blendControl.SelectedIndex == 0;
        _formFactorPanel.Visible = useFormFactor;
        _shapePanel.Visible = !useFormFactor;

        _formFactorSlider.Enabled = useFormFactor;
        _formFactorNum.Enabled = useFormFactor;

        bool s1HasShape = !bothG0 && s1 >= ContinuityOrder.G1;
        bool s2HasShape = !bothG0 && s2 >= ContinuityOrder.G1;
        bool canLockShape = s1HasShape && s2HasShape;

        _lockShapeCheck.Enabled = canLockShape;
        _side1ShapeSlider.Enabled = s1HasShape;
        _side1ShapeNum.Enabled = s1HasShape;
        _side2ShapeSlider.Enabled = s2HasShape;
        _side2ShapeNum.Enabled = s2HasShape;
    }

    public void UpdateUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    public void UpdateDiagnostics(RhinoCurveBlendOutput? output, string? error)
    {
        if (output is null)
        {
            _statusLabel.Text = "Solve failed";
            _diagnosticsLabel.Height = 32;
            _diagnosticsLabel.Text = error ?? "Unable to solve curve blend.";
            return;
        }

        // Sync surface availability from actual evaluated endpoints if geometry changed.
        if (output.Side1HasSurface != _side1HasSurface || output.Side2HasSurface != _side2HasSurface)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            var p = _definition.Parameters;
            RefreshAlignmentDropDownIfNeeded(_side1Align, ref _side1HasSurface, output.Side1HasSurface);
            RefreshAlignmentDropDownIfNeeded(_side2Align, ref _side2HasSurface, output.Side2HasSurface);
            _side1Align.SelectedIndex = AlignmentEnumToIndex(p.Side1Alignment, _side1HasSurface);
            _side2Align.SelectedIndex = AlignmentEnumToIndex(p.Side2Alignment, _side2HasSurface);
            _suppressEvents = prev;
        }

        string rebuiltTag = (output.Side1WasRebuilt || output.Side2WasRebuilt) ? " | Rebuilt" : "";
        string planarTag = _definition.Parameters.Planar ? " | Planar" : "";
        _statusLabel.Text = $"Single-Span Deg {output.EffectiveDegree} ({output.ControlPoints.Length} CVs){rebuiltTag}{planarTag}";

        var m1 = output.Metrics.Side1;
        var m2 = output.Metrics.Side2;
        var pCur = _definition.Parameters;

        string s1Line = FormatSideDiag("S1", pCur.Side1Continuity, m1);
        string s2Line = FormatSideDiag("S2", pCur.Side2Continuity, m2);

        if (output.PlanarGrazingWarning)
        {
            _diagnosticsLabel.Height = 42;
            _diagnosticsLabel.Text = $"{s1Line}\n{s2Line}\nWarning: Planar grazing angle clamped.";
        }
        else
        {
            _diagnosticsLabel.Height = 30;
            _diagnosticsLabel.Text = $"{s1Line}\n{s2Line}";
        }
    }

    private static string FormatSideDiag(string prefix, ContinuityOrder cont, CurveSideContinuityMetrics m) => cont switch
    {
        ContinuityOrder.G0 => $"{prefix}: G0 {m.PositionError:F4}",
        ContinuityOrder.G1 => $"{prefix}: G0 {m.PositionError:F4} | G1 {m.TangentAngleDeg:F2}°",
        ContinuityOrder.G2 => $"{prefix}: G0 {m.PositionError:F4} | G1 {m.TangentAngleDeg:F2}° | G2 {m.CurvatureAliasError:F3}",
        _ => $"{prefix}: G0 {m.PositionError:F4} | G1 {m.TangentAngleDeg:F2}° | G2 {m.CurvatureAliasError:F3} | G3 {m.CurvatureRateError:F3}"
    };

    private void EmitChanged()
    {
        if (_suppressEvents)
            return;

        SyncDefinitionFromControls();
        ParametersChanged?.Invoke(_definition.Clone());
    }

    private void SyncDefinitionFromControls()
    {
        var s1Cont = (ContinuityOrder)System.Math.Clamp(_side1Cont.SelectedIndex, 0, 3);
        var s2Cont = (ContinuityOrder)System.Math.Clamp(_side2Cont.SelectedIndex, 0, 3);
        bool formFactorAllowed = s1Cont == s2Cont && s1Cont >= ContinuityOrder.G1;

        var blendControl = formFactorAllowed && _blendControl.SelectedIndex == 0
            ? CurveBlendControlMode.FormFactor
            : CurveBlendControlMode.Shape;

        bool lockShape = _lockShapeCheck.Checked == true;
        double s1Shape = _side1ShapeNum.Value;
        double s2Shape = (_lockShapeCheck.Enabled && lockShape) ? s1Shape : _side2ShapeNum.Value;

        _definition.CreateMetadata = true;
        _definition.ShowControlPolygon = _showCvHullCheck.Checked == true;
        _definition.CreateHistory = _createHistoryCheck.Checked == true;

        _definition.Parameters = _definition.Parameters with
        {
            Side1Continuity = s1Cont,
            Side2Continuity = s2Cont,
            Side1Alignment = AlignmentIndexToEnum(_side1Align.SelectedIndex, _side1HasSurface),
            Side2Alignment = AlignmentIndexToEnum(_side2Align.SelectedIndex, _side2HasSurface),
            Planar = _planarCheck.Checked == true,
            ClosestPoint = _closestPointCheck.Checked == true,
            BlendControl = blendControl,
            FormFactor = _formFactorNum.Value,
            LockShapeControls = lockShape,
            Side1Shape = s1Shape,
            Side2Shape = s2Shape,
            Rebuild = _rebuildCheck.Enabled && _rebuildCheck.Checked == true
        };
    }

    // --- Alignment enum <-> dropdown index map (filtering Surface Flow when !HasSurface) ---

    private static void PopulateAlignmentDropDown(DropDown dd, bool hasSurface)
    {
        dd.Items.Clear();
        dd.Items.Add("Curve Flow");
        dd.Items.Add("Perpendicular");
        if (hasSurface)
            dd.Items.Add("Surface Flow");
        dd.Items.Add("Connect");
    }

    private static void RefreshAlignmentDropDownIfNeeded(DropDown dd, ref bool cachedHasSurface, bool newHasSurface)
    {
        if (cachedHasSurface == newHasSurface && dd.Items.Count > 0)
            return;

        cachedHasSurface = newHasSurface;
        PopulateAlignmentDropDown(dd, newHasSurface);
    }

    private static int AlignmentEnumToIndex(CurveAlignMode mode, bool hasSurface)
    {
        if (hasSurface)
        {
            return mode switch
            {
                CurveAlignMode.CurveFlow => 0,
                CurveAlignMode.Perpendicular => 1,
                CurveAlignMode.SurfaceFlow => 2,
                CurveAlignMode.Connect => 3,
                _ => 0
            };
        }

        return mode switch
        {
            CurveAlignMode.CurveFlow => 0,
            CurveAlignMode.Perpendicular => 1,
            CurveAlignMode.Connect => 2,
            _ => 0 // SurfaceFlow falls back to CurveFlow when no parent surface exists
        };
    }

    private static CurveAlignMode AlignmentIndexToEnum(int index, bool hasSurface)
    {
        if (hasSurface)
        {
            return index switch
            {
                1 => CurveAlignMode.Perpendicular,
                2 => CurveAlignMode.SurfaceFlow,
                3 => CurveAlignMode.Connect,
                _ => CurveAlignMode.CurveFlow
            };
        }

        return index switch
        {
            1 => CurveAlignMode.Perpendicular,
            2 => CurveAlignMode.Connect,
            _ => CurveAlignMode.CurveFlow
        };
    }

    // --- Adaptive screen positioning & clamping ---

    private void ApplyAdaptiveSizeAndLocation()
    {
        try
        {
            var screens = Screen.Screens;
            var ownerScreen = Owner?.Screen ?? Screen.PrimaryScreen;
            var targetScreen = ownerScreen;

            int savedX = 0;
            int savedY = 0;
            bool hasSaved = FreeformBlendPlugin.Instance is { } plugin &&
                            plugin.TryGetCurveDialogLocation(out savedX, out savedY);

            if (hasSaved && screens is not null)
            {
                var probe = new PointF(savedX + BaseClientWidth * 0.5f, savedY + 24f);
                foreach (var sc in screens)
                {
                    if (sc.WorkingArea.Contains(probe))
                    {
                        targetScreen = sc;
                        break;
                    }
                }
            }

            var workArea = targetScreen?.WorkingArea ?? new RectangleF(0, 0, 1920, 1040);

            int maxW = System.Math.Max(304, (int)System.Math.Floor(workArea.Width * 0.45));
            int maxH = System.Math.Max(360, (int)System.Math.Floor(workArea.Height * 0.85));
            int targetW = System.Math.Min(BaseClientWidth, maxW);
            int targetH = System.Math.Min(BaseClientHeight, maxH);

            ClientSize = new Size(targetW, targetH);
            MinimumSize = ClientSize;

            int approxOuterW = targetW + 16;
            int approxOuterH = targetH + 38;

            int locX;
            int locY;
            if (hasSaved)
            {
                bool onAnyScreen = false;
                if (screens is not null)
                {
                    float sRight = savedX + approxOuterW;
                    float sBottom = savedY + approxOuterH;
                    foreach (var sc in screens)
                    {
                        var wa = sc.WorkingArea;
                        float overlapW = System.Math.Min(wa.Right, sRight) - System.Math.Max(wa.Left, savedX);
                        float overlapH = System.Math.Min(wa.Bottom, sBottom) - System.Math.Max(wa.Top, savedY);
                        if (overlapW >= 100f && overlapH >= 60f)
                        {
                            targetScreen = sc;
                            workArea = wa;
                            onAnyScreen = true;
                            break;
                        }
                    }
                }

                if (onAnyScreen)
                {
                    locX = ClampInt(savedX, (int)workArea.Left, (int)(workArea.Right - approxOuterW));
                    locY = ClampInt(savedY, (int)workArea.Top, (int)(workArea.Bottom - approxOuterH));
                }
                else
                {
                    (locX, locY) = ComputeDefaultLocation(workArea, approxOuterW, approxOuterH);
                }
            }
            else
            {
                (locX, locY) = ComputeDefaultLocation(workArea, approxOuterW, approxOuterH);
            }

            var targetLoc = new Point(locX, locY);
            _initialTargetLocation = targetLoc;
            Location = targetLoc;
            _lastValidLocation = targetLoc;
        }
        catch
        {
            ClientSize = new Size(BaseClientWidth, BaseClientHeight);
        }
    }

    private static (int X, int Y) ComputeDefaultLocation(RectangleF workArea, int outerW, int outerH)
    {
        int x = (int)workArea.Left + 44;
        int y = (int)workArea.Top + 120;
        x = ClampInt(x, (int)workArea.Left, (int)(workArea.Right - outerW));
        y = ClampInt(y, (int)workArea.Top, (int)(workArea.Bottom - outerH));
        return (x, y);
    }

    private static int ClampInt(int value, int min, int max)
    {
        if (max < min) return min;
        return System.Math.Clamp(value, min, max);
    }

    // --- Focus & WPF popup safety ---

    private bool IsAnyNumericStepperFocused() =>
        _formFactorNum.HasFocus || _side1ShapeNum.HasFocus || _side2ShapeNum.HasFocus;

    private bool IsSpaceConsumingControlFocused() =>
        _planarCheck.HasFocus || _closestPointCheck.HasFocus || _lockShapeCheck.HasFocus ||
        _rebuildCheck.HasFocus || _showCvHullCheck.HasFocus || _createHistoryCheck.HasFocus;

    private bool IsAnyButtonFocused() =>
        _undoBtn.HasFocus || _redoBtn.HasFocus || _defaultsBtn.HasFocus ||
        _cancelBtn.HasFocus || _applyBtn.HasFocus;

    private bool IsAnyDropDownOpen()
    {
        foreach (var dd in _allDropDowns)
        {
            if (GetWpfBoolProperty(dd.ControlObject, "IsDropDownOpen"))
                return true;
        }
        return false;
    }

    private bool IsAnyDropDownFocused()
    {
        foreach (var dd in _allDropDowns)
        {
            if (dd.HasFocus ||
                GetWpfBoolProperty(dd.ControlObject, "IsKeyboardFocusWithin") ||
                GetWpfBoolProperty(dd.ControlObject, "IsDropDownOpen"))
            {
                return true;
            }
        }
        return false;
    }

    private bool IsWpfWindowOrPopupActive()
    {
        if (!Visible)
            return false;

        object? nativeWindow = ControlObject;
        if (GetWpfBoolProperty(nativeWindow, "IsActive") ||
            GetWpfBoolProperty(nativeWindow, "IsKeyboardFocusWithin"))
        {
            return true;
        }

        return IsAnyDropDownOpen();
    }

    private static bool GetWpfBoolProperty(object? nativeControl, string propertyName)
    {
        if (nativeControl is null)
            return false;

        try
        {
            var prop = nativeControl.GetType().GetProperty(propertyName);
            if (prop is not null && prop.PropertyType == typeof(bool))
                return prop.GetValue(nativeControl) is true;
        }
        catch
        {
            // Ignore on non-WPF platforms or if native handle is torn down.
        }

        return false;
    }

    // --- Compact control factories ---

    private static CheckBox CreateCheckBox(string text, string? toolTip = null) => new()
    {
        Text = text,
        Font = UiFont,
        ToolTip = toolTip ?? string.Empty
    };

    private static NumericStepper CreateStepper(
        double min, double max, double increment, int decimals, int width, string? toolTip = null) => new()
    {
        MinValue = min,
        MaxValue = max,
        Increment = increment,
        DecimalPlaces = decimals,
        Width = width,
        Height = CompactControlHeight,
        Font = UiFont,
        ToolTip = toolTip ?? string.Empty
    };

    private static Button CreateButton(string text, int width = -1, string? toolTip = null)
    {
        var btn = new Button
        {
            Text = text,
            Font = UiFont,
            Height = CompactButtonHeight,
            ToolTip = toolTip ?? string.Empty
        };
        if (width > 0)
            btn.Width = width;
        return btn;
    }

    private static Slider CreateSmoothSlider(int min, int max, int tickFreq)
    {
        var s = new Slider
        {
            MinValue = min,
            MaxValue = max,
            TickFrequency = tickFreq,
            SnapToTick = false,
            Height = CompactControlHeight
        };

        try
        {
            var native = s.ControlObject;
            if (native is not null)
            {
                var type = native.GetType();
                type.GetProperty("IsMoveToPointEnabled")?.SetValue(native, true);
                var tpProp = type.GetProperty("TickPlacement");
                if (tpProp is not null && tpProp.PropertyType.IsEnum)
                    tpProp.SetValue(native, Enum.ToObject(tpProp.PropertyType, 0)); // TickPlacement.None
            }
        }
        catch
        {
            // Ignore on non-WPF platforms.
        }

        return s;
    }

    private static void ApplyCompactWpfFont(Control control, double fontSizeDip)
    {
        try
        {
            var native = control.ControlObject;
            native?.GetType().GetProperty("FontSize")?.SetValue(native, fontSizeDip);
        }
        catch
        {
            // Ignore on non-WPF platforms.
        }
    }

    private static void DisableHorizontalScrollBar(Scrollable scrollable)
    {
        static void ApplyToObject(object? obj, int depth)
        {
            if (obj is null || depth > 4)
                return;

            var type = obj.GetType();
            var hProp = type.GetProperty("HorizontalScrollBarVisibility");
            if (hProp is not null && hProp.PropertyType.IsEnum)
                hProp.SetValue(obj, Enum.ToObject(hProp.PropertyType, 0)); // ScrollBarVisibility.Disabled
            var vProp = type.GetProperty("VerticalScrollBarVisibility");
            if (vProp is not null && vProp.PropertyType.IsEnum)
                vProp.SetValue(obj, Enum.ToObject(vProp.PropertyType, 1)); // ScrollBarVisibility.Auto

            var childProp = type.GetProperty("Child") ?? type.GetProperty("Content");
            if (childProp is not null && childProp.GetIndexParameters().Length == 0)
            {
                var nested = childProp.GetValue(obj);
                if (nested is not null && !ReferenceEquals(nested, obj))
                    ApplyToObject(nested, depth + 1);
            }
        }

        try
        {
            ApplyToObject(scrollable.ControlObject, 0);
            scrollable.LoadComplete += (_, _) =>
            {
                try { ApplyToObject(scrollable.ControlObject, 0); }
                catch { /* Ignore on non-WPF platforms. */ }
            };
        }
        catch
        {
            // Ignore on non-WPF platforms.
        }
    }

    private static Panel MakeDivider() => new()
    {
        Height = 1,
        BackgroundColor = new Color(SystemColors.ControlText, 0.18f)
    };

    private static Label MakeLeftLabel(string text, int width) => new()
    {
        Text = text,
        Font = UiFont,
        Width = width,
        Wrap = WrapMode.None,
        TextAlignment = TextAlignment.Left,
        VerticalAlignment = VerticalAlignment.Center
    };

    private static Control MakeLabeledRow(string labelText, Control control, int labelWidth) => new TableLayout
    {
        Spacing = new Size(4, 0),
        Rows =
        {
            new TableRow(
                new TableCell(MakeLeftLabel(labelText, labelWidth), false),
                new TableCell(control, true))
        }
    };

    private static Control MakeSliderRow(string labelText, Slider slider, NumericStepper stepper, int labelWidth) => new TableLayout
    {
        Spacing = new Size(4, 0),
        Rows =
        {
            new TableRow(
                new TableCell(MakeLeftLabel(labelText, labelWidth), false),
                new TableCell(slider, true),
                new TableCell(stepper, false))
        }
    };

    private static DropDown CreateCompactDropDown(params string[] items)
    {
        var dd = new DropDown
        {
            Font = UiFont,
            Height = CompactControlHeight
        };
        foreach (string item in items)
            dd.Items.Add(item);
        return dd;
    }

    private static DropDown CreateContinuityDropDown() =>
        CreateCompactDropDown("G0 Position", "G1 Tangent", "G2 Curvature", "G3 Curvature");
}
