using System;
using System.Collections.Generic;
using System.Linq;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact 2-tab (Align / Options) modeless Alias 2026-style Control Window for Curve Align
/// (Curve -> Curve and Curve -> Surface). Built on <see cref="AliasControlFormBase"/> and
/// <see cref="ControlWindowPrimitives"/> with pinned structure/G0–G3 single-line diagnostics
/// and <c>[↶] [↷] [Defaults]   [Cancel] [Apply / Update]</c> button bar.
/// </summary>
public sealed class FreeformCurveAlignDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 336;
    private const int BaseClientHeight = 510;
    private const int ScaleSliderMinInt = -1000;
    private const int ScaleSliderMaxInt = 1000;
    private const double ScaleSliderMinVal = -4.0;
    private const double ScaleSliderMaxVal = 4.0;

    private sealed class ScaleRowState
    {
        public required Slider Slider { get; init; }
        public required NumericStepper Stepper { get; init; }
        public double StoredScale { get; set; } = 1.0;
    }

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private bool _masterHasSurface;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _applyBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;
        _vectorPanel.SetPickEnabled(!active);

        if (active)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            try
            {
                _masterHasSurface = true;
                UpdateConditionalVisibility();
            }
            finally
            {
                _suppressEvents = prev;
            }
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Step 2/2: Select master curve, edge, surface, or Isoparm";
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
        }
        else
        {
            _statusLabel.TextColor = SystemColors.ControlText;
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
        }
    }

    public void SetPreSelectionPrompt(string prompt, string? detailHint = null, bool isWarning = false)
    {
        if (!_preSelectionMode)
            return;

        _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
        _statusLabel.Text = prompt;
        _diagnosticsLabel.TextColor = isWarning
            ? Color.FromArgb(215, 125, 25)
            : ControlWindowPrimitives.MutedTextColor;
        _diagnosticsLabel.Text = string.IsNullOrWhiteSpace(detailHint)
            ? ControlWindowPrimitives.PreSelectionHintText
            : detailHint;
    }

    public void UpdateMasterHasSurface(bool masterHasSurface)
    {
        _masterHasSurface = masterHasSurface;
    }

    public CurveAlignDefinition GetCurrentDefinitionSnapshot()
    {
        SyncDefinitionFromControls();
        return _definition.Clone();
    }
    private CurveAlignDefinition _definition;
    private readonly SliderSettleGuard _sliderSettleGuard;

    // --- Tab 1: Align ---
    // 1. Align Options
    private readonly DropDown _continuity = ControlWindowPrimitives.CreateContinuityDropDown();
    private readonly CheckBox _lockPositionCv = ControlWindowPrimitives.CreateCheckBox(
        "Lock Position CV",
        "Keep endpoint CV (CV 0) frozen while adjusting G1/G2/G3 interior CVs");
    private readonly CheckBox _flipMasterDir = ControlWindowPrimitives.CreateCheckBox(
        "Flip Master Dir",
        "Reverse target tangent direction along the master curve or surface");
    private readonly CheckBox _blendingCheck = ControlWindowPrimitives.CreateCheckBox(
        "Blending",
        "Propagate smooth falloff across extra interior CVs");
    private readonly CheckBox _explicitControlCheck = ControlWindowPrimitives.CreateCheckBox(
        "Explicit Control",
        "Rebuild curve to explicit Degree and Span counts (OFF = preserve or minimally elevate)");

    // 2. Blending Options
    private readonly Panel _blendingPanel = new();
    private readonly NumericStepper _extraCvs = ControlWindowPrimitives.CreateStepper(0, 16, 1, 0, 52, "Extra CVs inside the blending band");
    private readonly Slider _blendFactorSlider = ControlWindowPrimitives.CreateSmoothSlider(-100, 100, 50);
    private readonly NumericStepper _blendFactorNum = ControlWindowPrimitives.CreateStepper(
        -1.00, 1.00, 0.05, 2, 56,
        "0 = linear falloff, >0 = faster decay inward, <0 = deeper propagation inward");
    private readonly DropDown _oppositeEndLock = ControlWindowPrimitives.CreateCompactDropDown(
        "Free", "G0 Position", "G1 Tangent", "G2 Curvature", "G3 Curvature");

    // 3. Explicit Control
    private readonly Panel _explicitPanel = new();
    private readonly NumericStepper _degreeNum = ControlWindowPrimitives.CreateStepper(1, 11, 1, 0, 50, "Curve Degree");
    private readonly NumericStepper _spansNum = ControlWindowPrimitives.CreateStepper(1, 32, 1, 0, 50, "Curve Spans");

    // 4. Surface Target (conditional when Master has a surface)
    private readonly Panel _surfaceTargetPanel = new();
    private readonly DropDown _surfaceAlignMode = ControlWindowPrimitives.CreateCompactDropDown("U/V", "Vector");
    private readonly Panel _uvDirPanel = new();
    private readonly DropDown _surfaceUvDir = ControlWindowPrimitives.CreateCompactDropDown("Auto", "U", "V");
    private readonly Panel _vectorHostPanel = new();
    private readonly VectorOptionsPanel _vectorPanel = new(includeNormalOption: true, labelWidth: 64);

    // 5. CV Adjustment (Signed Ratio Scale, matching Alias 2026 Curves)
    private readonly Panel _scalePanel = new();
    private readonly Slider _tanScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _tanScaleNum = ControlWindowPrimitives.CreateStepper(-50.0, 50.0, 0.05, 2, 62, "Signed Tangent Scale multiplier");

    private readonly Panel _g2ScalePanel = new();
    private readonly CheckBox _autoScaleG2 = ControlWindowPrimitives.CreateCheckBox(
        "AutoScale G2",
        "Proportionally scale G2 CV arm when adjusting tangent scale");
    private readonly Slider _g2ScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _g2ScaleNum = ControlWindowPrimitives.CreateStepper(-50.0, 50.0, 0.05, 2, 62, "Signed Curvature (G2) Scale multiplier");

    private readonly Panel _g3ScalePanel = new();
    private readonly CheckBox _autoScaleG3 = ControlWindowPrimitives.CreateCheckBox(
        "AutoScale G3",
        "Proportionally scale G3 CV arm when adjusting tangent or curvature scale (mutually exclusive with AutoScale G2)");
    private readonly Slider _g3ScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _g3ScaleNum = ControlWindowPrimitives.CreateStepper(-50.0, 50.0, 0.05, 2, 62, "Signed G3 Scale multiplier");

    private readonly ScaleRowState _tanRow;
    private readonly ScaleRowState _g2Row;
    private readonly ScaleRowState _g3Row;

    // 6. Attach Point (when Master is Curve / Edge / Isoparm)
    private readonly Panel _attachPanel = new();
    private readonly Slider _attachSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 1000, 100);
    private readonly NumericStepper _attachNum = ControlWindowPrimitives.CreateStepper(0.000, 1.000, 0.01, 3, 62, "Attachment position [0, 1] along Master curve/edge");

    // --- Tab 2: Options ---
    private readonly DropDown _g2Metric = ControlWindowPrimitives.CreateCompactDropDown("Alias (0-1)", "Percent (%)");
    private readonly CheckBox _proxyDisplayCheck = ControlWindowPrimitives.CreateCheckBox(
        "Enable Proxy Display",
        "Overlay the original unaligned curve control hull in translucent green");
    private readonly CheckBox _showCvHullCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show CV Hull",
        "Display the aligned curve control polygon and CVs");
    private readonly DropDown _dragUpdate = ControlWindowPrimitives.CreateCompactDropDown(
        "Live", "Wireframe on Drag", "On Release");
    private readonly Slider _dragSensSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _dragSensNum = ControlWindowPrimitives.CreateStepper(
        0, 100, 1, 0, 52,
        "0 = default 1:1 drag speed; higher = finer / slower control (Ctrl = 0.15x)");
    private readonly DropDown _modifyMode = ControlWindowPrimitives.CreateCompactDropDown("In-Place", "Keep Original");
    private readonly CheckBox _createHistoryCheck = ControlWindowPrimitives.CreateCheckBox(
        "Create History",
        "Automatically update the aligned curve when the master geometry changes");
    private readonly CheckBox _makeNonRationalCheck = ControlWindowPrimitives.CreateCheckBox(
        "Make Non-Rational",
        "Convert weighted rational NURBS curve into unweighted Class-A non-rational curve");

    // --- Pinned Footer ---
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo Curve Align parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo Curve Align parameter change (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Defaults", 56, "Reset Curve Align parameters and display options to factory defaults");
    private readonly Button _revertBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel and close without modifying original curve (Esc)");
    private readonly Button _applyBtn = ControlWindowPrimitives.CreateButton("Apply", 58, "Commit aligned curve (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<CurveAlignDefinition>? ParametersChanged;
    public event Action<CurveAlignDefinition>? SliderDragging;
    public event Action? SliderDragCompleted;
    public event Action? RefreshViewVectorRequested;
    public event Action? PickVectorRequested;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? RevertRequested;
    public event Action? ApplyRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformCurveAlignDialog(CurveAlignDefinition initialDefinition, bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        _masterHasSurface = _preSelectionMode || _definition.HasMasterSurface;
        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);

        _tanRow = new ScaleRowState { Slider = _tanScaleSlider, Stepper = _tanScaleNum };
        _g2Row = new ScaleRowState { Slider = _g2ScaleSlider, Stepper = _g2ScaleNum };
        _g3Row = new ScaleRowState { Slider = _g3ScaleSlider, Stepper = _g3ScaleNum };

        _allDropDowns = new[]
        {
            _continuity, _oppositeEndLock, _surfaceAlignMode, _surfaceUvDir,
            _g2Metric, _dragUpdate, _modifyMode
        }.Concat(_vectorPanel.TrackedDropDowns).ToArray();

        _allSteppers =
        [
            _extraCvs, _blendFactorNum, _degreeNum, _spansNum,
            _tanScaleNum, _g2ScaleNum, _g3ScaleNum, _attachNum, _dragSensNum
        ];

        _allSpaceControls = new Control[]
        {
            _lockPositionCv, _flipMasterDir, _blendingCheck, _explicitControlCheck,
            _autoScaleG2, _autoScaleG3, _proxyDisplayCheck, _showCvHullCheck,
            _createHistoryCheck, _makeNonRationalCheck
        }.Concat(_vectorPanel.TrackedSpaceConsumingControls).ToArray();

        _allButtons = new[]
        {
            _undoBtn, _redoBtn, _resetBtn, _revertBtn, _applyBtn
        }.Concat(_vectorPanel.TrackedButtons).ToArray();

        Title = isEditMode ? "Freeform Curve Align (Edit)" : "Freeform Curve Align Control";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;
        _applyBtn.Text = isEditMode ? "Update" : "Apply";
        _modifyMode.Enabled = !isEditMode;

        BuildLayout();
        WireEvents();
        SyncFromDefinition(_definition);
        ApplyAdaptiveSizeAndLocation("CurveAlign", BaseClientWidth, BaseClientHeight);
    }

    private void BuildLayout()
    {
        var tabs = new TabControl
        {
            Pages =
            {
                BuildAlignTab(),
                BuildOptionsTab()
            }
        };
        ControlWindowPrimitives.ApplyCompactWpfFont(tabs);

        _undoBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); UndoRequested?.Invoke(); };
        _redoBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); RedoRequested?.Invoke(); };
        _resetBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); ResetRequested?.Invoke(); };
        _revertBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); RevertRequested?.Invoke(); };
        _applyBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); ApplyRequested?.Invoke(); };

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
                    new TableCell(_revertBtn, false),
                    new TableCell(_applyBtn, false))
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

    private TabPage BuildAlignTab()
    {
        var stack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 4,
            Padding = new Padding(5, 5, 5, 5)
        };

        // 1. Align Options
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Align Options"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Continuity", _continuity, 68));
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_lockPositionCv, _flipMasterDir));
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_blendingCheck, _explicitControlCheck));

        // 2. Blending Options
        _blendingPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Blending Options"),
                ControlWindowPrimitives.MakeLabeledRow("Extra CVs", _extraCvs, 68, stretchControl: false),
                ControlWindowPrimitives.MakeSliderRow("Blend Fact.", _blendFactorSlider, _blendFactorNum, 60),
                ControlWindowPrimitives.MakeLabeledRow("Opp. Lock", _oppositeEndLock, 68)
            }
        };
        stack.Items.Add(_blendingPanel);

        // 3. Explicit Control
        _explicitPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Explicit Control"),
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("Degree", 44), false),
                            new TableCell(_degreeNum, false),
                            new TableCell(null, true),
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("Spans", 38), false),
                            new TableCell(_spansNum, false))
                    }
                }
            }
        };
        stack.Items.Add(_explicitPanel);

        // 4. Surface Target
        _uvDirPanel.Content = ControlWindowPrimitives.MakeLabeledRow("UV Dir", _surfaceUvDir, 64);
        _vectorHostPanel.Content = _vectorPanel;
        _surfaceTargetPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Surface Target"),
                ControlWindowPrimitives.MakeLabeledRow("Align Type", _surfaceAlignMode, 64),
                _uvDirPanel,
                _vectorHostPanel
            }
        };
        stack.Items.Add(_surfaceTargetPanel);

        // 5. CV Adjustment (Scale)
        _g2ScalePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                _autoScaleG2,
                ControlWindowPrimitives.MakeSliderRow("G2 Scale", _g2ScaleSlider, _g2ScaleNum, 58)
            }
        };

        _g3ScalePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                _autoScaleG3,
                ControlWindowPrimitives.MakeSliderRow("G3 Scale", _g3ScaleSlider, _g3ScaleNum, 58)
            }
        };

        _scalePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("CV Adjustment (Scale)"),
                ControlWindowPrimitives.MakeSliderRow("Tan Scale", _tanScaleSlider, _tanScaleNum, 58),
                _g2ScalePanel,
                _g3ScalePanel
            }
        };
        stack.Items.Add(_scalePanel);

        // 6. Attach Point
        _attachPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Attach Point"),
                ControlWindowPrimitives.MakeSliderRow("Attach", _attachSlider, _attachNum, 50)
            }
        };
        stack.Items.Add(_attachPanel);

        return new TabPage
        {
            Text = "Align",
            Content = ControlWindowPrimitives.CreateVerticalScrollable(stack)
        };
    }

    private TabPage BuildOptionsTab()
    {
        var tipLabel = new Label
        {
            Text = "Hold Ctrl while dragging handles for 0.15x fine-tune.\nClick continuity pill in viewport to cycle G0–G3.",
            Font = ControlWindowPrimitives.DiagFont,
            TextColor = ControlWindowPrimitives.MutedTextColor
        };

        var stack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 5,
            Padding = new Padding(6, 6, 6, 6),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Display & Diagnostics"),
                ControlWindowPrimitives.MakeLabeledRow("G2 Metric", _g2Metric, 70),
                ControlWindowPrimitives.MakeCheckPairRow(_proxyDisplayCheck, _showCvHullCheck),
                new Panel { Height = 2 },
                ControlWindowPrimitives.MakeSectionHeader("Interaction & Build"),
                ControlWindowPrimitives.MakeLabeledRow("Drag Mode", _dragUpdate, 70),
                ControlWindowPrimitives.MakeSliderRow("Sensitivity", _dragSensSlider, _dragSensNum, 70),
                ControlWindowPrimitives.MakeLabeledRow("Modify Mode", _modifyMode, 70),
                ControlWindowPrimitives.MakeCheckPairRow(_createHistoryCheck, _makeNonRationalCheck),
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
        _continuity.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _lockPositionCv.CheckedChanged += (_, _) => EmitChanged();
        _flipMasterDir.CheckedChanged += (_, _) => EmitChanged();
        _blendingCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _explicitControlCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _extraCvs.ValueChanged += (_, _) => EmitChanged();
        BindLinearSliderAndStepper(_blendFactorSlider, _blendFactorNum, 100.0);
        _oppositeEndLock.SelectedIndexChanged += (_, _) => EmitChanged();

        _degreeNum.ValueChanged += (_, _) => EmitChanged();
        _spansNum.ValueChanged += (_, _) => EmitChanged();

        _surfaceAlignMode.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _surfaceUvDir.SelectedIndexChanged += (_, _) => EmitChanged();
        _vectorPanel.SpecChanged += _ => EmitChanged();
        _vectorPanel.RefreshViewRequested += () => RefreshViewVectorRequested?.Invoke();
        _vectorPanel.PickVectorRequested += () => PickVectorRequested?.Invoke();

        BindScaleRow(_tanRow);
        _autoScaleG2.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_autoScaleG2.Checked == true && _autoScaleG3.Checked == true)
            {
                _suppressEvents = true;
                _autoScaleG3.Checked = false;
                _suppressEvents = false;
            }
            EmitChanged();
        };
        BindScaleRow(_g2Row);

        _autoScaleG3.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_autoScaleG3.Checked == true && _autoScaleG2.Checked == true)
            {
                _suppressEvents = true;
                _autoScaleG2.Checked = false;
                _suppressEvents = false;
            }
            EmitChanged();
        };
        BindScaleRow(_g3Row);

        BindLinearSliderAndStepper(_attachSlider, _attachNum, 1000.0);

        // Tab 2 options
        _g2Metric.SelectedIndexChanged += (_, _) => EmitChanged();
        _proxyDisplayCheck.CheckedChanged += (_, _) => EmitChanged();
        _showCvHullCheck.CheckedChanged += (_, _) => EmitChanged();
        _dragUpdate.SelectedIndexChanged += (_, _) => EmitChanged();
        BindLinearSliderAndStepper(_dragSensSlider, _dragSensNum, 1.0);
        _modifyMode.SelectedIndexChanged += (_, _) => EmitChanged();
        _createHistoryCheck.CheckedChanged += (_, _) => EmitChanged();
        _makeNonRationalCheck.CheckedChanged += (_, _) => EmitChanged();

        AttachStandardShortcuts(
            onUndo: () => UndoRequested?.Invoke(),
            onRedo: () => RedoRequested?.Invoke(),
            onCancel: () => RevertRequested?.Invoke(),
            onConfirm: () => { if (!_preSelectionMode) ApplyRequested?.Invoke(); },
            beforeInvoke: () => _sliderSettleGuard.Stop());

        Closed += (_, _) => _sliderSettleGuard.Dispose();
    }

    private void BindScaleRow(ScaleRowState row)
    {
        row.Slider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double val = SliderIntToScale(row.Slider.Value);
            row.StoredScale = System.Math.Clamp(val, -50.0, 50.0);
            row.Stepper.Value = System.Math.Clamp(val, row.Stepper.MinValue, row.Stepper.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };

        row.Slider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();

        row.Stepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double val = System.Math.Clamp(row.Stepper.Value, -50.0, 50.0);
            row.StoredScale = val;
            // Visually clamp ONLY the slider thumb; preserve exact stepper value and StoredScale.
            row.Slider.Value = ScaleToSliderInt(val);
            _suppressEvents = false;
            EmitChanged();
        };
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
            EmitChanged();
        };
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

    public void SyncFromDefinition(CurveAlignDefinition def, Vector3d? resolvedVectorDir = null)
    {
        _suppressEvents = true;
        _definition = def.Clone();
        _masterHasSurface = _preSelectionMode || _definition.HasMasterSurface;
        var p = _definition.Parameters;

        _continuity.SelectedIndex = (int)p.Continuity;
        _lockPositionCv.Checked = p.LockPositionCv;
        _flipMasterDir.Checked = p.FlipMasterDirection;
        _blendingCheck.Checked = p.Blending;
        _explicitControlCheck.Checked = p.ExplicitControl;

        _extraCvs.Value = System.Math.Clamp(p.ExtraCvs, 0, 16);
        SetLinearSliderAndStepper(_blendFactorSlider, _blendFactorNum, p.BlendFactor, 100.0);
        _oppositeEndLock.SelectedIndex = System.Math.Clamp(p.OppositeEndLock + 1, 0, 4);

        int baseDeg = _definition.BaseCurveSnapshot?.Degree ?? 3;
        int baseSpans = _definition.BaseCurveSnapshot is { } snap
            ? System.Math.Max(1, snap.ControlPoints.Length - snap.Degree)
            : 1;
        _degreeNum.Value = System.Math.Clamp(p.ExplicitDegree ?? baseDeg, 1, 11);
        _spansNum.Value = System.Math.Clamp(p.ExplicitSpans ?? baseSpans, 1, 32);

        _surfaceAlignMode.SelectedIndex = (int)p.SurfaceAlignMode;
        _surfaceUvDir.SelectedIndex = (int)p.SurfaceUvDirection;
        _vectorPanel.SetSpec(p.VectorSpec, resolvedVectorDir);

        ApplyScaleRow(_tanRow, p.TangentScale);
        _autoScaleG2.Checked = p.EffectiveAutoScaleG2;
        ApplyScaleRow(_g2Row, p.CurvatureScale);
        _autoScaleG3.Checked = p.EffectiveAutoScaleG3;
        ApplyScaleRow(_g3Row, p.G3Scale);

        SetLinearSliderAndStepper(_attachSlider, _attachNum, p.AttachPoint, 1000.0);

        _g2Metric.SelectedIndex = (int)_definition.G2Metric;
        _proxyDisplayCheck.Checked = _definition.EnableProxyDisplay;
        _showCvHullCheck.Checked = _definition.ShowControlPolygon;
        _dragUpdate.SelectedIndex = (int)_definition.DragUpdate;
        SetLinearSliderAndStepper(_dragSensSlider, _dragSensNum, _definition.DragSensitivity, 1.0);
        _modifyMode.SelectedIndex = (int)p.ModifyMode;
        _createHistoryCheck.Checked = _definition.CreateHistory;
        _makeNonRationalCheck.Checked = p.MakeNonRational;

        UpdateConditionalVisibility();
        _suppressEvents = false;
    }

    public void UpdateVectorReadout(Vector3d? resolvedVectorDir)
    {
        _vectorPanel.UpdateResolvedReadout(resolvedVectorDir);
    }

    private void UpdateConditionalVisibility()
    {
        var cont = (ContinuityOrder)System.Math.Clamp(_continuity.SelectedIndex, 0, 3);
        bool g1Plus = cont >= ContinuityOrder.G1;
        bool g2Plus = cont >= ContinuityOrder.G2;
        bool g3Plus = cont >= ContinuityOrder.G3;
        bool vectorMode = _surfaceAlignMode.SelectedIndex == (int)CurveSurfaceAlignMode.Vector;

        _lockPositionCv.Enabled = g1Plus;
        _blendingPanel.Visible = _blendingCheck.Checked == true;
        _explicitPanel.Visible = _explicitControlCheck.Checked == true;

        _surfaceTargetPanel.Visible = _masterHasSurface;
        _uvDirPanel.Visible = _masterHasSurface && !vectorMode;
        _vectorHostPanel.Visible = _masterHasSurface && vectorMode;

        _scalePanel.Visible = g1Plus;
        _g2ScalePanel.Visible = g2Plus;
        _g3ScalePanel.Visible = g3Plus;

        _attachPanel.Visible = _definition.MasterKind != CurveAlignMasterKind.SurfaceInterior;
    }

    public void UpdateUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    public void UpdateDiagnostics(
        CurveAlignSolveResult? result,
        string? error,
        double modelAbsoluteTolerance)
    {
        if (result is null || !result.Success || result.Curve is null || result.Diagnostics is null)
        {
            _statusLabel.Text = "Curve Align solve failed";
            _diagnosticsLabel.Text = error ?? result?.ErrorMessage ?? "Unable to solve curve alignment.";
            return;
        }

        var crv = result.Curve;
        string ratTag = crv.IsRational ? " · Rational" : "";
        string targetTag = _definition.MasterKind switch
        {
            CurveAlignMasterKind.SurfaceInterior => "[Srf Interior]",
            CurveAlignMasterKind.SurfaceEdgeOrIsoparm => "[Srf Edge]",
            _ => _definition.HasMasterSurface ? "[COS]" : "[Curve]"
        };
        _statusLabel.Text =
            $"{targetTag} Deg {result.EffectiveDegree}/{result.EffectiveSpans}sp ({crv.ControlPoints.Length} CVs){ratTag}";

        var m = result.Diagnostics;
        var cont = _definition.Parameters.Continuity;
        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);

        bool g0Ok = m.PositionError <= g0Tol;
        bool g1Ok = cont < ContinuityOrder.G1 || m.TangentAngleDeg <= 0.1;
        bool g2Ok = cont < ContinuityOrder.G2
            || m.CurvatureAbsoluteError <= 1e-3
            || (_definition.G2Metric == G2MetricMode.AliasNormalized
                ? m.CurvatureAliasError <= 0.05
                : m.CurvatureRelativeError <= 0.02);
        bool g3Ok = cont < ContinuityOrder.G3 || m.CurvatureRateError <= 0.02;

        static string Mark(bool ok) => ok ? "✓" : "✗";
        string g2Text = _definition.G2Metric == G2MetricMode.AliasNormalized
            ? $"{m.CurvatureAliasError:F3}"
            : $"{m.CurvatureRelativeError * 100.0:F1}%";

        string diagLine = cont switch
        {
            ContinuityOrder.G0 => $"G0: {m.PositionError:F4} {Mark(g0Ok)}",
            ContinuityOrder.G1 => $"G0: {m.PositionError:F4} {Mark(g0Ok)} | G1: {m.TangentAngleDeg:F3}° {Mark(g1Ok)}",
            ContinuityOrder.G2 => $"G0: {m.PositionError:F4} {Mark(g0Ok)} | G1: {m.TangentAngleDeg:F3}° {Mark(g1Ok)} | G2: {g2Text} {Mark(g2Ok)}",
            _ => $"G0 {m.PositionError:F4}{Mark(g0Ok)} | G1 {m.TangentAngleDeg:F3}°{Mark(g1Ok)} | G2 {g2Text}{Mark(g2Ok)} | G3 {m.CurvatureRateError:F3}{Mark(g3Ok)}"
        };

        _diagnosticsLabel.Text = result.Warnings is { Count: > 0 }
            ? $"{diagLine}\n⚠ {result.Warnings[0]}"
            : diagLine;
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
        var cont = (ContinuityOrder)System.Math.Clamp(_continuity.SelectedIndex, 0, 3);
        bool explicitOn = _explicitControlCheck.Checked == true;
        bool autoG3 = _autoScaleG3.Checked == true;
        bool autoG2 = !autoG3 && _autoScaleG2.Checked == true;

        _definition.G2Metric = (G2MetricMode)System.Math.Clamp(_g2Metric.SelectedIndex, 0, 1);
        _definition.EnableProxyDisplay = _proxyDisplayCheck.Checked == true;
        _definition.ShowControlPolygon = _showCvHullCheck.Checked == true;
        _definition.DragUpdate = (DragUpdateMode)System.Math.Clamp(_dragUpdate.SelectedIndex, 0, 2);
        _definition.DragSensitivity = System.Math.Clamp(_dragSensNum.Value, 0.0, 100.0);
        _definition.CreateHistory = _createHistoryCheck.Checked == true;

        _definition.Parameters = _definition.Parameters with
        {
            Continuity = cont,
            LockPositionCv = _lockPositionCv.Checked == true,
            FlipMasterDirection = _flipMasterDir.Checked == true,
            ExplicitControl = explicitOn,
            ExplicitDegree = explicitOn ? (int)System.Math.Round(_degreeNum.Value) : null,
            ExplicitSpans = explicitOn ? (int)System.Math.Round(_spansNum.Value) : null,
            TangentScale = System.Math.Clamp(_tanRow.StoredScale, -50.0, 50.0),
            CurvatureScale = System.Math.Clamp(_g2Row.StoredScale, -50.0, 50.0),
            G3Scale = System.Math.Clamp(_g3Row.StoredScale, -50.0, 50.0),
            AutoScaleG2 = autoG2,
            AutoScaleG3 = autoG3,
            Blending = _blendingCheck.Checked == true,
            ExtraCvs = (int)System.Math.Round(_extraCvs.Value),
            BlendFactor = System.Math.Clamp(_blendFactorNum.Value, -1.0, 1.0),
            OppositeEndLock = System.Math.Clamp(_oppositeEndLock.SelectedIndex - 1, -1, 3),
            AttachPoint = System.Math.Clamp(_attachNum.Value, 0.0, 1.0),
            SurfaceAlignMode = (CurveSurfaceAlignMode)System.Math.Clamp(_surfaceAlignMode.SelectedIndex, 0, 1),
            SurfaceUvDirection = (CurveSurfaceUvDirection)System.Math.Clamp(_surfaceUvDir.SelectedIndex, 0, 2),
            VectorSpec = _vectorPanel.Spec,
            ModifyMode = (AlignModifyMode)System.Math.Clamp(_modifyMode.SelectedIndex, 0, 1),
            MakeNonRational = _makeNonRationalCheck.Checked == true
        };
    }

    private static void ApplyScaleRow(ScaleRowState row, double scale)
    {
        double clamped = System.Math.Clamp(scale, -50.0, 50.0);
        row.StoredScale = clamped;
        row.Stepper.Value = System.Math.Clamp(clamped, row.Stepper.MinValue, row.Stepper.MaxValue);
        row.Slider.Value = ScaleToSliderInt(clamped);
    }

    private static int ScaleToSliderInt(double scale)
    {
        double t = (scale - ScaleSliderMinVal) / (ScaleSliderMaxVal - ScaleSliderMinVal);
        double scaled = ScaleSliderMinInt + t * (ScaleSliderMaxInt - ScaleSliderMinInt);
        return (int)System.Math.Clamp(System.Math.Round(scaled), ScaleSliderMinInt, ScaleSliderMaxInt);
    }

    private static double SliderIntToScale(int sliderInt)
    {
        double t = (double)(sliderInt - ScaleSliderMinInt) / (ScaleSliderMaxInt - ScaleSliderMinInt);
        return System.Math.Round(ScaleSliderMinVal + t * (ScaleSliderMaxVal - ScaleSliderMinVal), 2);
    }

    private static void SetLinearSliderAndStepper(Slider slider, NumericStepper stepper, double value, double scale)
    {
        double clamped = System.Math.Clamp(value, stepper.MinValue, stepper.MaxValue);
        stepper.Value = clamped;
        slider.Value = (int)System.Math.Clamp(System.Math.Round(clamped * scale), slider.MinValue, slider.MaxValue);
    }
}
