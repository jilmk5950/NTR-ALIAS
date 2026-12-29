using System;
using System.Collections.Generic;
using System.Linq;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact 2-tab (Fillet / Options) 8pt Alias 2026.1-style modeless Control Window for Curve Fillet.
/// Built on <see cref="AliasControlFormBase"/> and <see cref="ControlWindowPrimitives"/> with
/// <see cref="SliderSettleGuard"/>, <see cref="VectorOptionsPanel"/>, Blend-style per-side Trim checkboxes,
/// pinned structure &amp; S1/S2 G0–G3 diagnostics, and <c>[↶] [↷] [Defaults]   [Cancel] [Build / Update]</c> bar.
/// </summary>
public sealed class FreeformCurveFilletDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 342;
    private const int BaseClientHeight = 560;

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private CurveFilletDefinition _definition;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _commitBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;
        _vectorPanel.SetPickEnabled(!active);

        if (active)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            try
            {
                UpdateTrimCheckBoxState(_trimSide1Check, true, _definition.TrimSide1, "Side 1 (Pink)");
                UpdateTrimCheckBoxState(_trimSide2Check, true, _definition.TrimSide2, "Side 2 (Yellow)");
            }
            finally
            {
                _suppressEvents = prev;
            }
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select first curve or surface edge (Pink)";
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
        }
        else
        {
            _statusLabel.TextColor = SystemColors.ControlText;
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
        }
    }

    public void SetPreSelectionPrompt(string prompt)
    {
        if (!_preSelectionMode)
            return;

        _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
        _statusLabel.Text = prompt;
        _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
    }

    public void FlushPendingEdits()
    {
        FlushPendingStepperCommit(forceEmit: true);
        SyncDefinitionFromControls();
    }

    public CurveFilletDefinition GetCurrentDefinitionSnapshot()
    {
        FlushPendingEdits();
        return _definition.Clone();
    }
    private readonly SliderSettleGuard _sliderSettleGuard;
    private readonly UITimer _stepperCommitTimer;
    private bool _stepperTypingActive;
    private bool _pendingStepperCommit;
    private double _sizeSliderMax = 50.0;
    private double _bothCenterSliderMax = 50.0;

    // --- Tab 1: Fillet ---
    // 1. Fillet Type / Size
    private readonly DropDown _constructionType = ControlWindowPrimitives.CreateCompactDropDown("Radius", "Chord");
    // Explicit dropdown ordering matches Alias 2026 UI while preserving wire enum values (G2CurvatureArc = 5).
    private static readonly FilletSectionType[] SectionTypes =
    [
        FilletSectionType.G0Chamfer,
        FilletSectionType.G1Circular,
        FilletSectionType.G1Tangent,
        FilletSectionType.G2Curvature,
        FilletSectionType.G2CurvatureArc,
        FilletSectionType.G3Curvature
    ];
    private readonly DropDown _sectionType = ControlWindowPrimitives.CreateCompactDropDown(
        "G0 Chamfer", "G1 Circular", "G1 Tangent", "G2 Curvature", "G2 Curvature/Arc", "G3 Curvature");

    private readonly Panel _curvatureSidePanel = new();
    private readonly DropDown _curvatureSide = ControlWindowPrimitives.CreateCompactDropDown(
        "Both", "Side 1 (Pink)", "Side 2 (Yellow)");

    private readonly Panel _specifyPanel = new();
    private readonly Label _specifyLabel = ControlWindowPrimitives.MakeLeftLabel("Specify", 74);
    private readonly DropDown _specifyMode = ControlWindowPrimitives.CreateCompactDropDown(
        "Tangent Offset", "Center Radius", "Both");
    private readonly DropDown _chordalType = ControlWindowPrimitives.CreateCompactDropDown(
        "Chordal Length", "Tangent Length");
    private readonly Panel _specifyControlHost = new();

    // Normal single size row
    private readonly Panel _singleSizePanel = new();
    private readonly Label _sizeLabel = ControlWindowPrimitives.MakeLeftLabel("Radius", 62);
    private readonly Slider _sizeSlider = ControlWindowPrimitives.CreateSmoothSlider(1, 1000, 100);
    private readonly NumericStepper _sizeNum = ControlWindowPrimitives.CreateStepper(
        0.01, 100000.0, 0.5, 3, 66, "Primary curve fillet size");

    // Dual size rows for Radius + Specify == Both
    private readonly Panel _bothSizePanel = new();
    private readonly Slider _bothOffsetSlider = ControlWindowPrimitives.CreateSmoothSlider(1, 1000, 100);
    private readonly NumericStepper _bothOffsetNum = ControlWindowPrimitives.CreateStepper(
        0.01, 100000.0, 0.5, 3, 66, "Tangent Offset radius determining contact points");
    private readonly Slider _bothCenterRadSlider = ControlWindowPrimitives.CreateSmoothSlider(1, 1000, 100);
    private readonly NumericStepper _bothCenterRadNum = ControlWindowPrimitives.CreateStepper(
        0.01, 100000.0, 0.5, 3, 66, "Target curvature radius at the arc-length midpoint");
    private readonly Label _effFormFactorLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        Text = "Eff. FF: 1.00"
    };

    // Form Factor row (visible for G1T/G2/G2Arc/G3 when not in Both mode)
    private readonly Panel _formFactorPanel = new();
    private readonly Slider _formFactorSlider = ControlWindowPrimitives.CreateSmoothSlider(10, 200, 20);
    private readonly NumericStepper _formFactorNum = ControlWindowPrimitives.CreateStepper(
        0.10, 2.00, 0.05, 2, 60, "Alias Form Factor [0.10..2.00] (1.0 = balanced; lower = sharper, higher = flatter)");

    // Bias & Lead rows (symmetric log sliders [-100..+100] <-> [0.20..5.00], 0 == 1.00)
    private readonly Panel _biasPanel = new();
    private readonly Slider _biasSlider = ControlWindowPrimitives.CreateSmoothSlider(-100, 100, 25);
    private readonly NumericStepper _biasNum = ControlWindowPrimitives.CreateStepper(
        CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead, 0.05, 2, 60,
        "Asymmetric contact offset ratio Side 1 / Side 2 [0.20..5.00] (1.0 = symmetric)");

    private readonly Panel _leadPanel = new();
    private readonly Slider _leadSlider = ControlWindowPrimitives.CreateSmoothSlider(-100, 100, 25);
    private readonly NumericStepper _leadNum = ControlWindowPrimitives.CreateStepper(
        CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead, 0.05, 2, 60,
        "Asymmetric shoulder fullness ratio Side 1 / Side 2 [0.20..5.00] (1.0 = balanced)");

    // Use Minimum Radius safety panel (Chord construction + FormFactor sections)
    private readonly Panel _minRadiusPanel = new();
    private readonly CheckBox _useMinRadiusCheck = ControlWindowPrimitives.CreateCheckBox(
        "Use Minimum Radius",
        "Automatically increase Form Factor when measured curvature radius drops below Minimum Radius");
    private readonly NumericStepper _minRadiusNum = ControlWindowPrimitives.CreateStepper(
        0.01, 100000.0, 0.25, 3, 66, "Minimum allowed curvature radius");
    private readonly Label _minRadiusStatusLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        Text = "Min R: —"
    };

    // 2. Fillet Plane
    private readonly DropDown _planeMode = ControlWindowPrimitives.CreateCompactDropDown("Automatic", "Specify");
    private readonly Panel _planeSpecifyPanel = new();
    private readonly VectorOptionsPanel _vectorPanel = new(includeNormalOption: false, labelWidth: 64);
    private readonly Label _manipIndicatorLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        Text = "Manip vector active (tilted in viewport)",
        Visible = false
    };

    // 3. Explicit Control
    private readonly CheckBox _explicitControlCheck = ControlWindowPrimitives.CreateCheckBox(
        "Explicit Control",
        "Specify explicit curve degree (up to 9) and span count (for G2 Curvature/Arc)");
    private readonly Panel _explicitPanel = new();
    private readonly NumericStepper _degreeNum = ControlWindowPrimitives.CreateStepper(
        1, 9, 1, 0, 50, "Curve degree [min..9]");
    private readonly Panel _spansHostPanel = new();
    private readonly NumericStepper _spansNum = ControlWindowPrimitives.CreateStepper(
        1, 3, 1, 0, 48, "Span count for G2 Curvature/Arc (1 = single-span Bezier; 2 or 3 = multi-span arc core)");

    // 4. Trim (Blend-style per-side checkboxes, no TrimType dropdown)
    private readonly CheckBox _trimSide1Check = ControlWindowPrimitives.CreateCheckBox(
        "Trim Side 1",
        "Trim or extend Side 1 (Pink) free curve to the fillet contact point");
    private readonly CheckBox _trimSide2Check = ControlWindowPrimitives.CreateCheckBox(
        "Trim Side 2",
        "Trim or extend Side 2 (Yellow) free curve to the fillet contact point");

    // --- Tab 2: Options ---
    private readonly CheckBox _showCombCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Curvature Comb",
        "Display dual-color curvature comb (cyan fillet + orange parent extensions)");
    private readonly Panel _combOptionsPanel = new();
    private readonly NumericStepper _combDensityNum = ControlWindowPrimitives.CreateStepper(
        8, 128, 4, 0, 56, "Curvature comb sample count along the fillet curve");
    private readonly Slider _combScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(5, 500, 50);
    private readonly NumericStepper _combScaleNum = ControlWindowPrimitives.CreateStepper(
        0.05, 20.0, 0.1, 2, 56, "Curvature comb visual scale");

    private readonly CheckBox _showCvHullCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show CV Hull",
        "Display curve control polygon and CVs");
    private readonly CheckBox _showLabelsCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Continuity Labels",
        "Display clickable S1/S2 G0–G3 continuity pills");
    private readonly DropDown _g2Metric = ControlWindowPrimitives.CreateCompactDropDown("Alias (0-1)", "Percent (%)");
    private readonly Slider _dragSensSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _dragSensNum = ControlWindowPrimitives.CreateStepper(
        0, 100, 1, 0, 52, "0 = 1:1 speed; higher = finer control (Ctrl = 0.15x)");
    private readonly CheckBox _createHistoryCheck = ControlWindowPrimitives.CreateCheckBox(
        "Create History",
        "Maintain associative construction history with parent curves/edges");

    // --- Pinned Footer ---
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo Curve Fillet parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo Curve Fillet parameter change (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Defaults", 56, "Reset Curve Fillet parameters to defaults");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel and close without committing (Esc)");
    private readonly Button _commitBtn = ControlWindowPrimitives.CreateButton("Build", 58, "Commit Curve Fillet (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<CurveFilletDefinition>? ParametersChanged;
    public event Action<CurveFilletDefinition>? SliderDragging;
    public event Action? SliderDragCompleted;
    public event Action? RefreshViewVectorRequested;
    public event Action? PickVectorRequested;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? CancelRequested;
    public event Action? CommitRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformCurveFilletDialog(CurveFilletDefinition initialDefinition, bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);
        _stepperCommitTimer = new UITimer { Interval = 0.50 };
        _stepperCommitTimer.Elapsed += (_, _) => FlushPendingStepperCommit();

        _allDropDowns = new[]
        {
            _constructionType, _sectionType, _curvatureSide, _specifyMode, _chordalType,
            _planeMode, _g2Metric
        }.Concat(_vectorPanel.TrackedDropDowns).ToArray();

        _allSteppers =
        [
            _sizeNum, _bothOffsetNum, _bothCenterRadNum, _formFactorNum, _biasNum, _leadNum, _minRadiusNum,
            _degreeNum, _spansNum, _combDensityNum, _combScaleNum, _dragSensNum
        ];

        _allSpaceControls = new Control[]
        {
            _useMinRadiusCheck, _explicitControlCheck, _trimSide1Check, _trimSide2Check,
            _showCombCheck, _showCvHullCheck, _showLabelsCheck, _createHistoryCheck
        }.Concat(_vectorPanel.TrackedSpaceConsumingControls).ToArray();

        _allButtons = new[]
        {
            _undoBtn, _redoBtn, _resetBtn, _cancelBtn, _commitBtn
        }.Concat(_vectorPanel.TrackedButtons).ToArray();

        Title = isEditMode ? "Freeform Curve Fillet (Edit)" : "Freeform Curve Fillet Control";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;
        _commitBtn.Text = isEditMode ? "Update" : "Build";

        BuildLayout();
        WireEvents();
        SyncFromDefinition(_definition);
        ApplyAdaptiveSizeAndLocation("CurveFillet", BaseClientWidth, BaseClientHeight);
    }

    private void BuildLayout()
    {
        var tabs = new TabControl
        {
            Pages =
            {
                BuildFilletTab(),
                BuildOptionsTab()
            }
        };
        ControlWindowPrimitives.ApplyCompactWpfFont(tabs);

        _undoBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); UndoRequested?.Invoke(); };
        _redoBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); RedoRequested?.Invoke(); };
        _resetBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); ResetRequested?.Invoke(); };
        _cancelBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); CancelRequested?.Invoke(); };
        _commitBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); CommitRequested?.Invoke(); };

        var buttonBar = new TableLayout
        {
            Spacing = new Size(3, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_undoBtn, false),
                    new TableCell(_redoBtn, false),
                    new TableCell(_resetBtn, false),
                    new TableCell(null, true),
                    new TableCell(_cancelBtn, false),
                    new TableCell(_commitBtn, false))
            }
        };

        var footer = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(1, 2, 1, 2),
            Items =
            {
                ControlWindowPrimitives.CreateDivider(),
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
                new TableRow(new TableCell(tabs, true)) { ScaleHeight = true },
                new TableRow(new TableCell(footer, true)) { ScaleHeight = false }
            }
        };
    }

    private TabPage BuildFilletTab()
    {
        var stack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 4,
            Padding = new Padding(5, 5, 5, 5)
        };

        // 1. Fillet Type / Size
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Fillet Type / Size"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Construction", _constructionType, 74));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Section", _sectionType, 74));

        _curvatureSidePanel.Content = ControlWindowPrimitives.MakeLabeledRow("Curvature", _curvatureSide, 74);
        stack.Items.Add(_curvatureSidePanel);

        _specifyControlHost.Content = _specifyMode;
        _specifyPanel.Content = new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_specifyLabel, false),
                    new TableCell(_specifyControlHost, true))
            }
        };
        stack.Items.Add(_specifyPanel);

        // Single size slider row (label updates dynamically)
        _singleSizePanel.Content = new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_sizeLabel, false),
                    new TableCell(_sizeSlider, true),
                    new TableCell(_sizeNum, false))
            }
        };
        stack.Items.Add(_singleSizePanel);

        // Dual size rows for Specify == Both
        _bothSizePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("Tangent Off.", _bothOffsetSlider, _bothOffsetNum, 66),
                ControlWindowPrimitives.MakeSliderRow("Center Rad.", _bothCenterRadSlider, _bothCenterRadNum, 66),
                _effFormFactorLabel
            }
        };
        stack.Items.Add(_bothSizePanel);

        _formFactorPanel.Content = ControlWindowPrimitives.MakeSliderRow("Form Fact.", _formFactorSlider, _formFactorNum, 62);
        stack.Items.Add(_formFactorPanel);

        _biasPanel.Content = ControlWindowPrimitives.MakeSliderRow("Bias", _biasSlider, _biasNum, 62);
        stack.Items.Add(_biasPanel);

        _leadPanel.Content = ControlWindowPrimitives.MakeSliderRow("Lead", _leadSlider, _leadNum, 62);
        stack.Items.Add(_leadPanel);

        _minRadiusPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 2,
            Padding = new Padding(2, 1, 0, 1),
            Items =
            {
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(_useMinRadiusCheck, true),
                            new TableCell(_minRadiusNum, false))
                    }
                },
                _minRadiusStatusLabel
            }
        };
        stack.Items.Add(_minRadiusPanel);

        // 2. Fillet Plane
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Fillet Plane"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Plane Mode", _planeMode, 74));
        _planeSpecifyPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                _vectorPanel,
                _manipIndicatorLabel
            }
        };
        stack.Items.Add(_planeSpecifyPanel);

        // 3. Explicit Control
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Explicit Control"));
        stack.Items.Add(_explicitControlCheck);
        _spansHostPanel.Content = new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Spans", 38), false),
                    new TableCell(_spansNum, false))
            }
        };
        _explicitPanel.Content = new TableLayout
        {
            Spacing = new Size(4, 0),
            Padding = new Padding(4, 1, 0, 2),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Degree", 46), false),
                    new TableCell(_degreeNum, false),
                    new TableCell(null, true),
                    new TableCell(_spansHostPanel, false))
            }
        };
        stack.Items.Add(_explicitPanel);

        // 4. Trim (Blend-style per-side checkboxes)
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Trim"));
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_trimSide1Check, _trimSide2Check));

        return new TabPage
        {
            Text = "Fillet",
            Content = ControlWindowPrimitives.CreateVerticalScrollable(stack)
        };
    }

    private TabPage BuildOptionsTab()
    {
        var tipLabel = new Label
        {
            Text = "Drag Pink / Yellow quadrant dots along the input curves to switch corners.\n" +
                   "Drag the blue size arrow to resize (Ctrl = 0.15x), or click the size badge to type exact values.\n" +
                   "Click S1 / S2 pills to cycle continuity. In Specify plane mode, drag the normal arrow to tilt.",
            Font = ControlWindowPrimitives.DiagFont,
            TextColor = ControlWindowPrimitives.MutedTextColor
        };

        _combOptionsPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeLabeledRow("Density", _combDensityNum, 62, stretchControl: false),
                ControlWindowPrimitives.MakeSliderRow("Scale", _combScaleSlider, _combScaleNum, 62)
            }
        };

        var stack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 5,
            Padding = new Padding(6, 6, 6, 6),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Curvature Comb"),
                _showCombCheck,
                _combOptionsPanel,
                new Panel { Height = 2 },
                ControlWindowPrimitives.MakeSectionHeader("Display / Diagnostics"),
                ControlWindowPrimitives.MakeCheckPairRow(_showCvHullCheck, _showLabelsCheck),
                ControlWindowPrimitives.MakeLabeledRow("G2 Metric", _g2Metric, 72),
                new Panel { Height = 2 },
                ControlWindowPrimitives.MakeSectionHeader("Interaction / History"),
                ControlWindowPrimitives.MakeSliderRow("Sensitivity", _dragSensSlider, _dragSensNum, 72),
                _createHistoryCheck,
                tipLabel
            }
        };

        return new TabPage
        {
            Text = "Options",
            Content = ControlWindowPrimitives.CreateVerticalScrollable(stack)
        };
    }

    private void WireEvents()
    {
        _constructionType.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            SyncSizeControlFromActiveMode();
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _sectionType.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateExplicitSpansBounds(resetToDefault: true);
            ClampDegreeToCurrentMinimum();
            SyncSizeControlFromActiveMode();
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _curvatureSide.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateExplicitSpansBounds(resetToDefault: false);
            ClampDegreeToCurrentMinimum();
            EmitChanged();
        };

        _specifyMode.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            SyncSizeControlFromActiveMode();
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _chordalType.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };

        // Single adaptive size slider <-> stepper
        _sizeSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double val = System.Math.Max(0.01, (_sizeSlider.Value / 1000.0) * _sizeSliderMax);
            _sizeNum.Value = System.Math.Clamp(val, _sizeNum.MinValue, _sizeNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _sizeSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _sizeNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            SyncAdaptiveSlider(_sizeSlider, _sizeNum.Value, ref _sizeSliderMax);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        // Both-mode Tangent Offset slider <-> stepper
        _bothOffsetSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double val = System.Math.Max(0.01, (_bothOffsetSlider.Value / 1000.0) * _sizeSliderMax);
            _bothOffsetNum.Value = System.Math.Clamp(val, _bothOffsetNum.MinValue, _bothOffsetNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _bothOffsetSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _bothOffsetNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            SyncAdaptiveSlider(_bothOffsetSlider, _bothOffsetNum.Value, ref _sizeSliderMax);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        // Both-mode Center Radius slider <-> stepper
        _bothCenterRadSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double val = System.Math.Max(0.01, (_bothCenterRadSlider.Value / 1000.0) * _bothCenterSliderMax);
            _bothCenterRadNum.Value = System.Math.Clamp(val, _bothCenterRadNum.MinValue, _bothCenterRadNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _bothCenterRadSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _bothCenterRadNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            SyncAdaptiveSlider(_bothCenterRadSlider, _bothCenterRadNum.Value, ref _bothCenterSliderMax);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        BindLinearSliderAndStepper(_formFactorSlider, _formFactorNum, 100.0);
        BindLogSliderAndStepper(_biasSlider, _biasNum);
        BindLogSliderAndStepper(_leadSlider, _leadNum);

        _useMinRadiusCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _minRadiusNum.ValueChanged += (_, _) => EmitStepperChanged();

        // Fillet Plane controls
        _planeMode.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _vectorPanel.SpecChanged += spec =>
        {
            if (_suppressEvents) return;
            _definition.Parameters = _definition.Parameters with
            {
                PlaneVector = spec,
                IsManipVector = false
            };
            _manipIndicatorLabel.Visible = false;
            EmitChanged();
        };
        _vectorPanel.RefreshViewRequested += () => RefreshViewVectorRequested?.Invoke();
        _vectorPanel.PickVectorRequested += () => PickVectorRequested?.Invoke();

        // Explicit Control
        _explicitControlCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateExplicitSpansBounds(resetToDefault: false);
            ClampDegreeToCurrentMinimum();
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _degreeNum.ValueChanged += (_, _) => EmitStepperChanged();
        _spansNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            ClampDegreeToCurrentMinimum();
            EmitStepperChanged();
        };

        // Trim checkboxes
        _trimSide1Check.CheckedChanged += (_, _) => EmitChanged();
        _trimSide2Check.CheckedChanged += (_, _) => EmitChanged();

        // Tab 2 Options
        _showCombCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _combDensityNum.ValueChanged += (_, _) => EmitStepperChanged();
        BindLinearSliderAndStepper(_combScaleSlider, _combScaleNum, 100.0);

        _showCvHullCheck.CheckedChanged += (_, _) => EmitChanged();
        _showLabelsCheck.CheckedChanged += (_, _) => EmitChanged();
        _g2Metric.SelectedIndexChanged += (_, _) => EmitChanged();
        BindLinearSliderAndStepper(_dragSensSlider, _dragSensNum, 1.0);
        _createHistoryCheck.CheckedChanged += (_, _) => EmitChanged();

        AttachStepperKeyboardGuards();

        AttachStandardShortcuts(
            onUndo: () => UndoRequested?.Invoke(),
            onRedo: () => RedoRequested?.Invoke(),
            onCancel: () => CancelRequested?.Invoke(),
            onConfirm: () => { if (_preSelectionMode) return; FlushPendingStepperCommit(); CommitRequested?.Invoke(); },
            beforeInvoke: () => { _sliderSettleGuard.Stop(); _stepperCommitTimer.Stop(); });

        Closed += (_, _) =>
        {
            _sliderSettleGuard.Dispose();
            _stepperCommitTimer.Stop();
            _stepperCommitTimer.Dispose();
        };
    }

    public void SyncFromDefinition(CurveFilletDefinition def, Vector3d? resolvedPlaneNormal = null)
    {
        _suppressEvents = true;
        _definition = def.Clone();
        var p = _definition.Parameters;

        _constructionType.SelectedIndex = System.Math.Clamp((int)p.ConstructionType, 0, 1);
        _sectionType.SelectedIndex = SectionTypeToIndex(p.SectionType);
        _curvatureSide.SelectedIndex = System.Math.Clamp((int)p.CurvatureSide, 0, 2);
        _specifyMode.SelectedIndex = System.Math.Clamp((int)p.SpecifyMode, 0, 2);
        _chordalType.SelectedIndex = System.Math.Clamp((int)p.ChordalType, 0, 1);

        double activeSingleSize = GetActiveSingleSizeValue(p);
        _sizeNum.Value = System.Math.Clamp(activeSingleSize, _sizeNum.MinValue, _sizeNum.MaxValue);
        SyncAdaptiveSlider(_sizeSlider, _sizeNum.Value, ref _sizeSliderMax);

        _bothOffsetNum.Value = System.Math.Clamp(p.Radius, _bothOffsetNum.MinValue, _bothOffsetNum.MaxValue);
        SyncAdaptiveSlider(_bothOffsetSlider, _bothOffsetNum.Value, ref _sizeSliderMax);

        _bothCenterRadNum.Value = System.Math.Clamp(p.CenterRadius, _bothCenterRadNum.MinValue, _bothCenterRadNum.MaxValue);
        SyncAdaptiveSlider(_bothCenterRadSlider, _bothCenterRadNum.Value, ref _bothCenterSliderMax);

        SetLinearSliderAndStepper(_formFactorSlider, _formFactorNum, p.FormFactor, 100.0);
        SetLogSliderAndStepper(_biasSlider, _biasNum, p.Bias);
        SetLogSliderAndStepper(_leadSlider, _leadNum, p.Lead);
        _useMinRadiusCheck.Checked = p.UseMinimumRadius;
        _minRadiusNum.Value = System.Math.Clamp(p.MinimumRadius, _minRadiusNum.MinValue, _minRadiusNum.MaxValue);

        _planeMode.SelectedIndex = System.Math.Clamp((int)p.PlaneMode, 0, 1);
        _vectorPanel.SetSpec(p.PlaneVector, resolvedPlaneNormal);
        _manipIndicatorLabel.Visible = p.PlaneMode == CurveFilletPlaneMode.Specify && p.IsManipVector;

        _explicitControlCheck.Checked = p.ExplicitControl;
        int defaultSpans = p.DefaultSpans();
        _spansNum.MinValue = 1;
        _spansNum.MaxValue = System.Math.Max(1, defaultSpans);
        _spansNum.Increment = System.Math.Max(1, defaultSpans - 1);
        _spansNum.Value = p.EffectiveSpans();

        int minDeg = p.MinimumDegree();
        _degreeNum.MinValue = minDeg;
        _degreeNum.MaxValue = CurveFilletParameters.MaxExplicitDegree;
        _degreeNum.Value = System.Math.Clamp(p.Degree, minDeg, CurveFilletParameters.MaxExplicitDegree);

        // Trim checkboxes: enable ONLY for FreeCurve inputs (or while pre-selecting); disable & uncheck for BrepEdge inputs.
        UpdateTrimCheckBoxState(_trimSide1Check, _preSelectionMode || _definition.CanTrimSide1, _definition.TrimSide1, "Side 1 (Pink)");
        UpdateTrimCheckBoxState(_trimSide2Check, _preSelectionMode || _definition.CanTrimSide2, _definition.TrimSide2, "Side 2 (Yellow)");

        _showCombCheck.Checked = _definition.ShowCurvatureComb;
        _combDensityNum.Value = System.Math.Clamp(_definition.CombDensity, 8, 128);
        SetLinearSliderAndStepper(_combScaleSlider, _combScaleNum, _definition.CombScale, 100.0);

        _showCvHullCheck.Checked = _definition.ShowControlPolygon;
        _showLabelsCheck.Checked = _definition.ShowContinuityLabels;
        _g2Metric.SelectedIndex = System.Math.Clamp((int)_definition.G2Metric, 0, 1);
        SetLinearSliderAndStepper(_dragSensSlider, _dragSensNum, _definition.DragSensitivity, 1.0);
        _createHistoryCheck.Checked = _definition.AutoUpdateHistory;

        UpdateConditionalVisibility();
        _suppressEvents = false;
    }

    public void UpdateUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    public void UpdateDiagnostics(
        RhinoCurveFilletOutput? output,
        string? error,
        double modelAbsoluteTolerance)
    {
        if (output is null)
        {
            _statusLabel.Text = "Curve Fillet solve failed";
            _diagnosticsLabel.Text = error ?? "Unable to solve Curve Fillet.";
            _effFormFactorLabel.Text = "Eff. FF: —";
            _minRadiusStatusLabel.Text = "Min R: —";
            return;
        }

        if (_definition.Parameters.PlaneMode == CurveFilletPlaneMode.Specify)
            _vectorPanel.UpdateResolvedReadout(output.FilletPlaneNormal);

        int deg = output.EffectiveDegree;
        int spans = System.Math.Max(1, output.EffectiveSpans);
        int cvCount = output.ControlPoints.Length > 0 ? output.ControlPoints.Length : (deg + 1);
        string spanPrefix = spans > 1 ? $"{spans}-Span" : "Single-Span";
        string centerRText = double.IsFinite(output.MeasuredCenterRadius) && output.MeasuredCenterRadius < 1e7
            ? $"{output.MeasuredCenterRadius:F3}"
            : "∞";
        string minRText = double.IsFinite(output.MeasuredMinRadius) && output.MeasuredMinRadius > 0.0 && output.MeasuredMinRadius < 1e7
            ? $"{output.MeasuredMinRadius:F3}"
            : "∞";
        _statusLabel.Text = $"{spanPrefix} Deg {deg} ({cvCount} CVs) | Center R: {centerRText} | Min R: {minRText}";

        _effFormFactorLabel.Text = output.CenterRadiusAchieved
            ? $"Eff. FF: {output.EffectiveFormFactor:F2} (Center R: {centerRText} ✓)"
            : $"Eff. FF: {output.EffectiveFormFactor:F2} (Clamped · Range [{output.ReachableMinCenterRadius:F2}..{output.ReachableMaxCenterRadius:F2}])";

        var p = _definition.Parameters;
        var (c1, c2) = p.ResolveSideContinuities();
        string s1Line = FormatSideDiag("S1", c1, output.Metrics.Side1, _definition.G2Metric, modelAbsoluteTolerance);
        string s2Line = FormatSideDiag("S2", c2, output.Metrics.Side2, _definition.G2Metric, modelAbsoluteTolerance);

        if (p.IsBothSpecifyActive && !output.CenterRadiusAchieved)
        {
            string warn = $"Center R {p.CenterRadius:F3} out of reachable range [{output.ReachableMinCenterRadius:F3}..{output.ReachableMaxCenterRadius:F3}]";
            _minRadiusStatusLabel.Text = $"Measured Min R: {minRText} (at t={output.MeasuredMinRadiusT:F2})";
            _diagnosticsLabel.Text = $"{s1Line}\n{s2Line}\n{warn}";
        }
        else if (p.SupportsMinimumRadius && p.UseMinimumRadius)
        {
            string minState = output.MinRadiusAchieved
                ? (output.MinRadiusAdjusted
                    ? $"Min R: {minRText} ✓ (Auto FF={output.EffectiveFormFactor:F2})"
                    : $"Min R: {minRText} ✓")
                : $"Min R: {minRText} < {p.MinimumRadius:F3} ✗ (FF={output.EffectiveFormFactor:F2})";
            _minRadiusStatusLabel.Text = minState;
            _diagnosticsLabel.Text = $"{s1Line}\n{s2Line}\n{minState}";
        }
        else
        {
            _minRadiusStatusLabel.Text = $"Measured Min R: {minRText} (at t={output.MeasuredMinRadiusT:F2})";
            _diagnosticsLabel.Text = $"{s1Line}\n{s2Line}";
        }
    }

    private static string FormatSideDiag(
        string sideName,
        ContinuityOrder cont,
        CurveSideContinuityMetrics m,
        G2MetricMode g2Metric,
        double modelTol)
    {
        bool ok = CurveFilletDisplayConduit.EvaluateContinuityPass(cont, m, g2Metric, modelTol);
        string mark = ok ? "✓" : "✗";
        string g2Text = g2Metric == G2MetricMode.AliasNormalized
            ? $"{m.CurvatureAliasError:F3}"
            : $"{m.CurvatureRelativeError * 100.0:F1}%";

        return cont switch
        {
            ContinuityOrder.G0 => $"{sideName} G0 {m.PositionError:F4} {mark}",
            ContinuityOrder.G1 => $"{sideName} G0 {m.PositionError:F4} | G1 {m.TangentAngleDeg:F3}° {mark}",
            ContinuityOrder.G2 => $"{sideName} G0 {m.PositionError:F4} | G1 {m.TangentAngleDeg:F3}° | G2 {g2Text} {mark}",
            _ => $"{sideName} G0 {m.PositionError:F4} | G1 {m.TangentAngleDeg:F3}° | G2 {g2Text} | G3 {m.CurvatureRateError:F3} {mark}"
        };
    }

    private static void UpdateTrimCheckBoxState(CheckBox check, bool canTrim, bool isChecked, string sideLabel)
    {
        check.Enabled = canTrim;
        check.Checked = canTrim && isChecked;
        check.ToolTip = canTrim
            ? $"Trim or extend {sideLabel} free curve to the fillet contact point"
            : $"Trimming is disabled because {sideLabel} is a surface edge (only free curves can be trimmed)";
    }

    private static int SectionTypeToIndex(FilletSectionType section)
    {
        int idx = Array.IndexOf(SectionTypes, section);
        return idx >= 0 ? idx : Array.IndexOf(SectionTypes, FilletSectionType.G1Circular);
    }

    private static FilletSectionType IndexToSectionType(int index) =>
        SectionTypes[System.Math.Clamp(index, 0, SectionTypes.Length - 1)];

    private void UpdateConditionalVisibility()
    {
        var construction = (CurveFilletConstructionType)System.Math.Clamp(_constructionType.SelectedIndex, 0, 1);
        var section = IndexToSectionType(_sectionType.SelectedIndex);
        var specify = (CurveFilletSpecifyMode)System.Math.Clamp(_specifyMode.SelectedIndex, 0, 2);
        var chordal = (CurveFilletChordalType)System.Math.Clamp(_chordalType.SelectedIndex, 0, 1);

        var probe = new CurveFilletParameters
        {
            ConstructionType = construction,
            SectionType = section,
            SpecifyMode = specify
        };
        bool supportsFormFactor = probe.SupportsFormFactor;
        bool supportsCurvatureSide = probe.SupportsCurvatureSide;
        bool supportsLead = probe.SupportsLead;
        bool supportsMinRadius = probe.SupportsMinimumRadius;
        bool isRadius = construction == CurveFilletConstructionType.Radius;
        bool isBoth = probe.IsBothSpecifyActive;

        _curvatureSidePanel.Visible = supportsCurvatureSide;

        // Specify (Radius + G1T/G2/G2Arc/G3) vs Chordal Type (Chord)
        if (isRadius)
        {
            _specifyPanel.Visible = supportsFormFactor;
            _specifyLabel.Text = "Specify";
            if (!ReferenceEquals(_specifyControlHost.Content, _specifyMode))
                _specifyControlHost.Content = _specifyMode;
        }
        else
        {
            _specifyPanel.Visible = true;
            _specifyLabel.Text = "Chordal Type";
            if (!ReferenceEquals(_specifyControlHost.Content, _chordalType))
                _specifyControlHost.Content = _chordalType;
        }

        // Dynamic single size label
        _sizeLabel.Text = ResolveSizeLabel(construction, section, specify, chordal);
        _singleSizePanel.Visible = !isBoth;
        _bothSizePanel.Visible = isBoth;
        _formFactorPanel.Visible = supportsFormFactor && !isBoth;
        _biasPanel.Visible = true;
        _leadPanel.Visible = supportsLead;
        _minRadiusPanel.Visible = supportsMinRadius;
        _minRadiusNum.Enabled = _useMinRadiusCheck.Checked == true;

        // Fillet Plane
        bool planeSpecify = _planeMode.SelectedIndex == (int)CurveFilletPlaneMode.Specify;
        _planeSpecifyPanel.Visible = planeSpecify;
        _manipIndicatorLabel.Visible = planeSpecify && _definition.Parameters.IsManipVector;

        // Explicit Control
        _explicitPanel.Visible = _explicitControlCheck.Checked == true;
        _spansHostPanel.Visible = section == FilletSectionType.G2CurvatureArc;

        // Curvature Comb options
        _combOptionsPanel.Visible = _showCombCheck.Checked == true;
    }

    private static string ResolveSizeLabel(
        CurveFilletConstructionType construction,
        FilletSectionType section,
        CurveFilletSpecifyMode specify,
        CurveFilletChordalType chordal)
    {
        if (construction == CurveFilletConstructionType.Chord)
            return chordal == CurveFilletChordalType.TangentLength ? "Tan Len" : "Chord";

        if (section == FilletSectionType.G1Circular)
            return "Radius";
        if (section == FilletSectionType.G0Chamfer)
            return "Offset";

        return specify == CurveFilletSpecifyMode.CenterRadius ? "Center R" : "Offset";
    }

    private void SyncSizeControlFromActiveMode()
    {
        bool prev = _suppressEvents;
        _suppressEvents = true;

        var construction = (CurveFilletConstructionType)System.Math.Clamp(_constructionType.SelectedIndex, 0, 1);
        var section = IndexToSectionType(_sectionType.SelectedIndex);
        var specify = (CurveFilletSpecifyMode)System.Math.Clamp(_specifyMode.SelectedIndex, 0, 2);

        bool supportsFF = new CurveFilletParameters { SectionType = section }.SupportsFormFactor;
        double val;
        if (construction == CurveFilletConstructionType.Chord)
            val = _definition.Parameters.ChordLength;
        else if (supportsFF && specify == CurveFilletSpecifyMode.CenterRadius)
            val = _definition.Parameters.CenterRadius;
        else
            val = _definition.Parameters.Radius;

        _sizeNum.Value = System.Math.Clamp(val, _sizeNum.MinValue, _sizeNum.MaxValue);
        SyncAdaptiveSlider(_sizeSlider, _sizeNum.Value, ref _sizeSliderMax);

        _bothOffsetNum.Value = System.Math.Clamp(_definition.Parameters.Radius, _bothOffsetNum.MinValue, _bothOffsetNum.MaxValue);
        SyncAdaptiveSlider(_bothOffsetSlider, _bothOffsetNum.Value, ref _sizeSliderMax);

        _bothCenterRadNum.Value = System.Math.Clamp(_definition.Parameters.CenterRadius, _bothCenterRadNum.MinValue, _bothCenterRadNum.MaxValue);
        SyncAdaptiveSlider(_bothCenterRadSlider, _bothCenterRadNum.Value, ref _bothCenterSliderMax);

        _suppressEvents = prev;
    }

    private void UpdateExplicitSpansBounds(bool resetToDefault)
    {
        var section = IndexToSectionType(_sectionType.SelectedIndex);
        var curvSide = (FilletCurvatureSides)System.Math.Clamp(_curvatureSide.SelectedIndex, 0, 2);
        int defaultSpans = new CurveFilletParameters { SectionType = section, CurvatureSide = curvSide }.DefaultSpans();

        bool prev = _suppressEvents;
        _suppressEvents = true;
        _spansNum.MinValue = 1;
        _spansNum.MaxValue = System.Math.Max(1, defaultSpans);
        _spansNum.Increment = System.Math.Max(1, defaultSpans - 1);

        if (section != FilletSectionType.G2CurvatureArc)
        {
            _spansNum.Value = 1;
        }
        else if (resetToDefault || _spansNum.Value > 1)
        {
            _spansNum.Value = defaultSpans;
        }
        else
        {
            _spansNum.Value = 1;
        }

        _suppressEvents = prev;
    }

    private void ClampDegreeToCurrentMinimum()
    {
        var section = IndexToSectionType(_sectionType.SelectedIndex);
        var tempParams = _definition.Parameters with
        {
            SectionType = section,
            CurvatureSide = (FilletCurvatureSides)System.Math.Clamp(_curvatureSide.SelectedIndex, 0, 2),
            ExplicitControl = _explicitControlCheck.Checked == true,
            Spans = section == FilletSectionType.G2CurvatureArc
                ? (int)System.Math.Clamp(System.Math.Round(_spansNum.Value), 1, 3)
                : 1
        };
        int minDeg = tempParams.MinimumDegree();

        bool prev = _suppressEvents;
        _suppressEvents = true;
        _degreeNum.MinValue = minDeg;
        if (_degreeNum.Value < minDeg)
            _degreeNum.Value = minDeg;
        _suppressEvents = prev;
    }

    private static double GetActiveSingleSizeValue(CurveFilletParameters p)
    {
        if (p.ConstructionType == CurveFilletConstructionType.Chord)
            return p.ChordLength;
        if (p.SupportsFormFactor && p.ResolveEffectiveSpecify() == CurveFilletSpecifyMode.CenterRadius)
            return p.CenterRadius;
        return p.Radius;
    }

    private static void SyncAdaptiveSlider(Slider slider, double value, ref double sliderMax)
    {
        sliderMax = System.Math.Max(20.0, System.Math.Max(sliderMax, value * 2.0));
        int pos = (int)System.Math.Clamp(
            System.Math.Round((value / sliderMax) * 1000.0),
            slider.MinValue,
            slider.MaxValue);
        slider.Value = pos;
    }

    private void BindLinearSliderAndStepper(Slider slider, NumericStepper stepper, double scale)
    {
        slider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            stepper.Value = System.Math.Clamp(slider.Value / scale, stepper.MinValue, stepper.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };

        slider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();

        stepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            slider.Value = (int)System.Math.Clamp(System.Math.Round(stepper.Value * scale), slider.MinValue, slider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };
    }

    private void BindLogSliderAndStepper(Slider slider, NumericStepper stepper)
    {
        slider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            stepper.Value = System.Math.Clamp(LogSliderToValue(slider.Value), stepper.MinValue, stepper.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };

        slider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();

        stepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            slider.Value = System.Math.Clamp(ValueToLogSlider(stepper.Value), slider.MinValue, slider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };
    }

    private static int ValueToLogSlider(double value)
    {
        double clamped = System.Math.Clamp(value, CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead);
        return (int)System.Math.Clamp(
            System.Math.Round(100.0 * System.Math.Log(clamped) / System.Math.Log(5.0)),
            -100,
            100);
    }

    private static double LogSliderToValue(int sliderPos)
    {
        int clamped = System.Math.Clamp(sliderPos, -100, 100);
        if (clamped == 0)
            return 1.0;
        return System.Math.Clamp(
            System.Math.Pow(5.0, clamped / 100.0),
            CurveFilletParameters.MinBiasLead,
            CurveFilletParameters.MaxBiasLead);
    }

    private static void SetLogSliderAndStepper(Slider slider, NumericStepper stepper, double value)
    {
        double clamped = System.Math.Clamp(value, stepper.MinValue, stepper.MaxValue);
        stepper.Value = clamped;
        slider.Value = System.Math.Clamp(ValueToLogSlider(clamped), slider.MinValue, slider.MaxValue);
    }

    private static void SetLinearSliderAndStepper(Slider slider, NumericStepper stepper, double value, double scale)
    {
        double clamped = System.Math.Clamp(value, stepper.MinValue, stepper.MaxValue);
        stepper.Value = clamped;
        slider.Value = (int)System.Math.Clamp(System.Math.Round(clamped * scale), slider.MinValue, slider.MaxValue);
    }

    /// <summary>
    /// Returns the currently keyboard-focused <see cref="NumericStepper"/> (if any) so
    /// <see cref="CurveFilletEditSession"/> can preserve input focus across Rhino viewport redraws.
    /// </summary>
    public NumericStepper? GetFocusedNumericStepper()
    {
        foreach (var s in _allSteppers)
        {
            if (s.HasFocus || ControlWindowPrimitives.GetWpfBoolProperty(s.ControlObject, "IsKeyboardFocusWithin"))
                return s;
        }
        return null;
    }

    public void RestoreNumericStepperFocus(NumericStepper stepper)
    {
        if (stepper is null || !Visible)
            return;

        if (!stepper.HasFocus && !ControlWindowPrimitives.GetWpfBoolProperty(stepper.ControlObject, "IsKeyboardFocusWithin"))
        {
            try { stepper.Focus(); }
            catch { /* Ignore if control is tearing down. */ }
        }
    }

    private void AttachStepperKeyboardGuards()
    {
        foreach (var stepper in _allSteppers)
        {
            stepper.KeyDown += (_, e) =>
            {
                if (e.Key == Keys.Enter)
                {
                    e.Handled = true;
                    _stepperTypingActive = false;
                    FlushPendingStepperCommit(forceEmit: true);
                    return;
                }

                if (IsNumericEditKey(e.Key))
                    _stepperTypingActive = true;
            };

            stepper.LostFocus += (_, _) =>
            {
                _stepperTypingActive = false;
                FlushPendingStepperCommit();
            };
        }
    }

    private static bool IsNumericEditKey(Keys key) =>
        (key >= Keys.D0 && key <= Keys.D9) ||
        (key >= Keys.Keypad0 && key <= Keys.Keypad9) ||
        key is Keys.Period or Keys.Decimal or Keys.Minus or Keys.Subtract or Keys.Backspace or Keys.Delete;

    private void EmitStepperChanged()
    {
        if (_suppressEvents)
            return;

        bool isKeyboardEditing = _stepperTypingActive || GetFocusedNumericStepper() is not null;
        if (isKeyboardEditing && _stepperTypingActive)
        {
            _pendingStepperCommit = true;
            _stepperCommitTimer.Stop();
            _stepperCommitTimer.Start();
            return;
        }

        EmitChanged();
    }

    private void FlushPendingStepperCommit(bool forceEmit = false)
    {
        _stepperCommitTimer.Stop();
        if (!_pendingStepperCommit && !forceEmit)
            return;

        _pendingStepperCommit = false;
        _stepperTypingActive = false;
        EmitChanged();
    }

    private void EmitSliderDragging()
    {
        if (_suppressEvents)
            return;

        SyncDefinitionFromControls();
        _sliderSettleGuard.NotifyDragTick();
        SliderDragging?.Invoke(_definition.Clone());
    }

    private void CompleteSliderDrag()
    {
        SyncDefinitionFromControls();
        SliderDragCompleted?.Invoke();
    }

    private void EmitChanged()
    {
        if (_suppressEvents)
            return;

        SyncDefinitionFromControls();
        ParametersChanged?.Invoke(_definition.Clone());
    }

    private void SyncDefinitionFromControls()
    {
        var construction = (CurveFilletConstructionType)System.Math.Clamp(_constructionType.SelectedIndex, 0, 1);
        var section = IndexToSectionType(_sectionType.SelectedIndex);
        var curvSide = (FilletCurvatureSides)System.Math.Clamp(_curvatureSide.SelectedIndex, 0, 2);
        var specify = (CurveFilletSpecifyMode)System.Math.Clamp(_specifyMode.SelectedIndex, 0, 2);
        var chordal = (CurveFilletChordalType)System.Math.Clamp(_chordalType.SelectedIndex, 0, 1);
        var planeMode = (CurveFilletPlaneMode)System.Math.Clamp(_planeMode.SelectedIndex, 0, 1);

        var probe = new CurveFilletParameters
        {
            ConstructionType = construction,
            SectionType = section,
            SpecifyMode = specify
        };
        bool supportsFF = probe.SupportsFormFactor;
        bool isBoth = probe.IsBothSpecifyActive;

        double radius = _definition.Parameters.Radius;
        double centerRadius = _definition.Parameters.CenterRadius;
        double chordLength = _definition.Parameters.ChordLength;

        if (isBoth)
        {
            radius = System.Math.Clamp(_bothOffsetNum.Value, 0.01, 100000.0);
            centerRadius = System.Math.Clamp(_bothCenterRadNum.Value, 0.01, 100000.0);
        }
        else if (construction == CurveFilletConstructionType.Chord)
        {
            chordLength = System.Math.Clamp(_sizeNum.Value, 0.01, 100000.0);
        }
        else if (supportsFF && specify == CurveFilletSpecifyMode.CenterRadius)
        {
            centerRadius = System.Math.Clamp(_sizeNum.Value, 0.01, 100000.0);
        }
        else
        {
            radius = System.Math.Clamp(_sizeNum.Value, 0.01, 100000.0);
        }

        int spans = section == FilletSectionType.G2CurvatureArc
            ? (int)System.Math.Clamp(System.Math.Round(_spansNum.Value), 1, 3)
            : 1;

        var nextParams = _definition.Parameters with
        {
            ConstructionType = construction,
            SectionType = section,
            CurvatureSide = curvSide,
            SpecifyMode = specify,
            ChordalType = chordal,
            Radius = radius,
            CenterRadius = centerRadius,
            ChordLength = chordLength,
            FormFactor = System.Math.Clamp(_formFactorNum.Value, CurveFilletParameters.MinFormFactor, CurveFilletParameters.MaxFormFactor),
            Bias = System.Math.Clamp(_biasNum.Value, CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead),
            Lead = System.Math.Clamp(_leadNum.Value, CurveFilletParameters.MinBiasLead, CurveFilletParameters.MaxBiasLead),
            UseMinimumRadius = _useMinRadiusCheck.Checked == true,
            MinimumRadius = System.Math.Clamp(_minRadiusNum.Value, 0.01, 100000.0),
            PlaneMode = planeMode,
            PlaneVector = _vectorPanel.Spec,
            ExplicitControl = _explicitControlCheck.Checked == true,
            Degree = (int)System.Math.Clamp(System.Math.Round(_degreeNum.Value), 1, CurveFilletParameters.MaxExplicitDegree),
            Spans = spans
        };

        int minDeg = nextParams.MinimumDegree();
        if (nextParams.Degree < minDeg)
            nextParams = nextParams with { Degree = minDeg };

        _definition.Parameters = nextParams;
        _definition.TrimSide1 = (_preSelectionMode || _definition.CanTrimSide1) && _trimSide1Check.Checked == true;
        _definition.TrimSide2 = (_preSelectionMode || _definition.CanTrimSide2) && _trimSide2Check.Checked == true;

        _definition.ShowCurvatureComb = _showCombCheck.Checked == true;
        _definition.CombDensity = (int)System.Math.Clamp(System.Math.Round(_combDensityNum.Value), 8, 128);
        _definition.CombScale = System.Math.Clamp(_combScaleNum.Value, 0.05, 20.0);

        _definition.ShowControlPolygon = _showCvHullCheck.Checked == true;
        _definition.ShowContinuityLabels = _showLabelsCheck.Checked == true;
        _definition.G2Metric = (G2MetricMode)System.Math.Clamp(_g2Metric.SelectedIndex, 0, 1);
        _definition.DragSensitivity = System.Math.Clamp(_dragSensNum.Value, 0.0, 100.0);
        _definition.AutoUpdateHistory = _createHistoryCheck.Checked == true;
    }
}
