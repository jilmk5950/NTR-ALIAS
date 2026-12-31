using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.AcceleratedSurface;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact 2-tab (Accelerated / Options) 8pt Alias 2026.1-style modeless Control Window
/// for Freeform Accelerated Surface.
/// </summary>
public sealed class FreeformAcceleratedSurfaceDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 340;
    private const int BaseClientHeight = 470;
    private const double MinLengthMag = 0.1;
    private const double MaxLengthMag = 100000.0;
    private const double MinNormalDist = -100000.0;
    private const double MaxNormalDist = 100000.0;

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private bool _canFlipLengthSide = true;
    private bool _isClosedLoop;
    private AcceleratedSurfaceDefinition _definition;

    private readonly SliderSettleGuard _sliderSettleGuard;
    private readonly UITimer _stepperCommitTimer;
    private bool _stepperTypingActive;
    private bool _pendingStepperCommit;
    private double _lengthSliderMax = 50.0;
    private double _normalSliderMax = 25.0;

    // --- Tab 1: Accelerated ---
    private readonly Slider _lengthSlider = ControlWindowPrimitives.CreateSmoothSlider(-1000, 1000, 200);
    private readonly NumericStepper _lengthNum = ControlWindowPrimitives.CreateStepper(
        -MaxLengthMag, MaxLengthMag, 0.5, 3, 66, "Geodesic offset length along parent surface (negative flips side when allowed)");
    private readonly Button _flipSideBtn = ControlWindowPrimitives.CreateButton(
        "Flip Side", 76, "Flip offset length to the opposite side (interior curves on surface only)");

    private readonly Slider _normalDistSlider = ControlWindowPrimitives.CreateSmoothSlider(-1000, 1000, 200);
    private readonly NumericStepper _normalDistNum = ControlWindowPrimitives.CreateStepper(
        MinNormalDist, MaxNormalDist, 0.5, 3, 66, "Signed normal displacement of the free edge at the input curve");
    private readonly Button _flipNormalBtn = ControlWindowPrimitives.CreateButton(
        "Flip Normal", 76, "Flip normal distance to the opposite side of the supporting surface");

    private readonly DropDown _continuity = ControlWindowPrimitives.CreateCompactDropDown(
        "G1 Tangent", "G2 Curvature", "G3 Curvature");

    private readonly Slider _formFactorSlider = ControlWindowPrimitives.CreateSmoothSlider(10, 200, 19);
    private readonly NumericStepper _formFactorNum = ControlWindowPrimitives.CreateStepper(
        0.10, 2.00, 0.05, 2, 66, "Acceleration shape [0.10..2.00]: >1 flatter lead-in, <1 gentler earlier curve");

    private readonly DropDown _startFlow = ControlWindowPrimitives.CreateCompactDropDown(
        "Default", "Edge Align", "Perpendicular");
    private readonly DropDown _endFlow = ControlWindowPrimitives.CreateCompactDropDown(
        "Default", "Edge Align", "Perpendicular");
    private readonly Panel _flowPanel = new();

    private readonly DropDown _trimType = ControlWindowPrimitives.CreateCompactDropDown(
        "Off", "Curves on Surface", "Automatic");

    // --- Tab 2: Options ---
    private readonly DropDown _outputType = ControlWindowPrimitives.CreateCompactDropDown(
        "Single Surface", "Multiple Surfaces");
    private readonly CheckBox _bezierCheck = ControlWindowPrimitives.CreateCheckBox(
        "Bezier Surfaces", "Solve as strict 1x1 single-span C2 Bezier patches");
    private readonly Panel _bezierPanel = new();

    private readonly CheckBox _explicitControlCheck = ControlWindowPrimitives.CreateCheckBox(
        "Explicit Control", "Specify exact U/V degree and span counts");
    private readonly Panel _explicitPanel = new();
    private readonly NumericStepper _uDegNum = ControlWindowPrimitives.CreateStepper(
        1, 9, 1, 0, 48, "U degree along input curve (1..9)");
    private readonly NumericStepper _uSpansNum = ControlWindowPrimitives.CreateStepper(
        1, 32, 1, 0, 48, "U span count along input curve (1..32)");
    private readonly NumericStepper _vDegNum = ControlWindowPrimitives.CreateStepper(
        3, 9, 1, 0, 48, "V degree across profile (min depends on continuity)");
    private readonly NumericStepper _vSpansNum = ControlWindowPrimitives.CreateStepper(
        1, 16, 1, 0, 48, "V span count across profile (1..16)");

    private readonly CheckBox _showCvHullCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Control Polygon", "Display orange control hull and yellow CVs");
    private readonly DropDown _dragUpdate = ControlWindowPrimitives.CreateCompactDropDown(
        "Live", "Wireframe on Drag", "On Release");
    private readonly Slider _dragSensSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _dragSensNum = ControlWindowPrimitives.CreateStepper(
        0, 100, 1, 0, 52, "0 = 1:1 speed; higher = finer control (Ctrl = 0.15x)");
    private readonly CheckBox _createHistoryCheck = ControlWindowPrimitives.CreateCheckBox(
        "Create History", "Maintain associative construction history with parent curves and surfaces");

    // --- Pinned Footer ---
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo parameter change (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Defaults", 56, "Reset Accelerated Surface parameters to defaults");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel and close without committing (Esc)");
    private readonly Button _commitBtn = ControlWindowPrimitives.CreateButton("Build", 58, "Commit Accelerated Surface (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public bool IsPreSelectionMode => _preSelectionMode;

    public event Action<AcceleratedSurfaceDefinition>? ParametersChanged;
    public event Action<AcceleratedSurfaceDefinition>? SliderDragging;
    public event Action? SliderDragCompleted;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? CancelRequested;
    public event Action? CommitRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformAcceleratedSurfaceDialog(
        AcceleratedSurfaceDefinition initialDefinition,
        bool canFlipLengthSide,
        bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        _canFlipLengthSide = canFlipLengthSide;
        _isClosedLoop = initialDefinition.IsClosedLoop;

        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);
        _stepperCommitTimer = new UITimer { Interval = 0.50 };
        _stepperCommitTimer.Elapsed += (_, _) => FlushPendingStepperCommit();

        _allDropDowns = [_continuity, _startFlow, _endFlow, _trimType, _outputType, _dragUpdate];
        _allSteppers = [_lengthNum, _normalDistNum, _formFactorNum, _uDegNum, _uSpansNum, _vDegNum, _vSpansNum, _dragSensNum];
        _allSpaceControls = [_bezierCheck, _explicitControlCheck, _showCvHullCheck, _createHistoryCheck];
        _allButtons = [_flipSideBtn, _flipNormalBtn, _undoBtn, _redoBtn, _resetBtn, _cancelBtn, _commitBtn];

        Title = isEditMode ? "Freeform Accelerated Surface (Edit)" : "Freeform Accelerated Surface Control";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;
        _commitBtn.Text = isEditMode ? "Update" : "Build";

        BuildLayout();
        WireEvents();
        SyncFromDefinition(_definition, canFlipLengthSide, _isClosedLoop);
        AttachStandardShortcuts(
            onUndo: () => UndoRequested?.Invoke(),
            onRedo: () => RedoRequested?.Invoke(),
            onCancel: () => CancelRequested?.Invoke(),
            onConfirm: () => { if (!_preSelectionMode) CommitRequested?.Invoke(); },
            beforeInvoke: FlushPendingEdits);
        ApplyAdaptiveSizeAndLocation("AcceleratedSurface", BaseClientWidth, BaseClientHeight);
    }

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _commitBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;

        if (active)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select surface edge(s) or curve-on-surface for Accelerated Surface";
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
        }
        else
        {
            _statusLabel.TextColor = SystemColors.ControlText;
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
        }

        UpdateLengthBoundsAndFlipState();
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
        FlushPendingStepperCommit();
    }

    public AcceleratedSurfaceDefinition GetCurrentDefinitionSnapshot()
    {
        FlushPendingEdits();
        return _definition.Clone();
    }

    private void BuildLayout()
    {
        var tabs = new TabControl
        {
            Pages =
            {
                BuildAcceleratedTab(),
                BuildOptionsTab()
            }
        };
        ControlWindowPrimitives.ApplyCompactWpfFont(tabs);

        _undoBtn.Click += (_, _) => { FlushPendingEdits(); _sliderSettleGuard.Stop(); UndoRequested?.Invoke(); };
        _redoBtn.Click += (_, _) => { FlushPendingEdits(); _sliderSettleGuard.Stop(); RedoRequested?.Invoke(); };
        _resetBtn.Click += (_, _) => { FlushPendingEdits(); _sliderSettleGuard.Stop(); ResetRequested?.Invoke(); };
        _cancelBtn.Click += (_, _) => { FlushPendingEdits(); _sliderSettleGuard.Stop(); CancelRequested?.Invoke(); };
        _commitBtn.Click += (_, _) => { FlushPendingEdits(); _sliderSettleGuard.Stop(); CommitRequested?.Invoke(); };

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

    private TabPage BuildAcceleratedTab()
    {
        var stack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 5,
            Padding = new Padding(6, 6, 6, 6)
        };

        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Dimensions"));
        stack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Length", _lengthSlider, _lengthNum, 68));
        stack.Items.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(null, true),
                    new TableCell(_flipSideBtn, false))
            }
        });
        stack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Normal Dist", _normalDistSlider, _normalDistNum, 68));
        stack.Items.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(null, true),
                    new TableCell(_flipNormalBtn, false))
            }
        });

        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Continuity / Shape"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Continuity", _continuity, 68));
        stack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Form Factor", _formFactorSlider, _formFactorNum, 68));

        _flowPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 4,
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Flow Control"),
                ControlWindowPrimitives.MakeLabeledRow("Start Flow", _startFlow, 68),
                ControlWindowPrimitives.MakeLabeledRow("End Flow", _endFlow, 68)
            }
        };
        stack.Items.Add(_flowPanel);

        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Parent Trim"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Trim Type", _trimType, 68));

        return new TabPage
        {
            Text = "Accelerated",
            Content = ControlWindowPrimitives.CreateVerticalScrollable(stack)
        };
    }

    private TabPage BuildOptionsTab()
    {
        var tipLabel = new Label
        {
            Text = "Viewport: Click Continuity pill (G1/G2/G3) or Start/End Flow badges.\n" +
                   "Drag Length arrow (signed when side is flippable), Normal Distance arrow, " +
                   "or gold Form Factor handle (Ctrl = 0.15x). Quick right-click commits.",
            Font = ControlWindowPrimitives.DiagFont,
            TextColor = ControlWindowPrimitives.MutedTextColor,
            Wrap = WrapMode.Word
        };

        _bezierPanel.Content = new StackLayout
        {
            Padding = new Padding(14, 0, 0, 0),
            Items = { _bezierCheck }
        };

        _explicitPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 4,
            Padding = new Padding(14, 1, 0, 2),
            Items =
            {
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("U Deg", 44), false),
                            new TableCell(_uDegNum, false),
                            new TableCell(null, true),
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("U Spans", 48), false),
                            new TableCell(_uSpansNum, false))
                    }
                },
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("V Deg", 44), false),
                            new TableCell(_vDegNum, false),
                            new TableCell(null, true),
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("V Spans", 48), false),
                            new TableCell(_vSpansNum, false))
                    }
                }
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
                ControlWindowPrimitives.MakeSectionHeader("Surface Structure"),
                ControlWindowPrimitives.MakeLabeledRow("Output Type", _outputType, 76),
                _bezierPanel,
                _explicitControlCheck,
                _explicitPanel,
                new Panel { Height = 2 },
                ControlWindowPrimitives.MakeSectionHeader("Display / Control Options"),
                _showCvHullCheck,
                ControlWindowPrimitives.MakeLabeledRow("Drag Update", _dragUpdate, 76),
                ControlWindowPrimitives.MakeSliderRow("Sensitivity", _dragSensSlider, _dragSensNum, 76),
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
        // Length slider <-> stepper
        _lengthSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double val = (_lengthSlider.Value / 1000.0) * _lengthSliderMax;
            if (!(_preSelectionMode || _canFlipLengthSide))
                val = System.Math.Max(MinLengthMag, val);
            else if (System.Math.Abs(val) < MinLengthMag)
                val = val < 0.0 ? -MinLengthMag : MinLengthMag;
            _lengthNum.Value = System.Math.Clamp(val, _lengthNum.MinValue, _lengthNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _lengthSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _lengthNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            SyncAdaptiveSignedSlider(_lengthSlider, _lengthNum.Value, ref _lengthSliderMax, allowNegative: _preSelectionMode || _canFlipLengthSide);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        _flipSideBtn.Click += (_, _) =>
        {
            FlushPendingEdits();
            if (!(_preSelectionMode || _canFlipLengthSide))
                return;
            _suppressEvents = true;
            double flipped = -_lengthNum.Value;
            if (System.Math.Abs(flipped) < MinLengthMag)
                flipped = MinLengthMag;
            _lengthNum.Value = System.Math.Clamp(flipped, _lengthNum.MinValue, _lengthNum.MaxValue);
            SyncAdaptiveSignedSlider(_lengthSlider, _lengthNum.Value, ref _lengthSliderMax, allowNegative: true);
            _suppressEvents = false;
            EmitChanged();
        };

        // Normal Distance slider <-> stepper
        _normalDistSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double val = (_normalDistSlider.Value / 1000.0) * _normalSliderMax;
            _normalDistNum.Value = System.Math.Clamp(val, _normalDistNum.MinValue, _normalDistNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _normalDistSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _normalDistNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            SyncAdaptiveSignedSlider(_normalDistSlider, _normalDistNum.Value, ref _normalSliderMax, allowNegative: true);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        _flipNormalBtn.Click += (_, _) =>
        {
            FlushPendingEdits();
            _suppressEvents = true;
            double flipped = -_normalDistNum.Value;
            _normalDistNum.Value = System.Math.Clamp(flipped, MinNormalDist, MaxNormalDist);
            SyncAdaptiveSignedSlider(_normalDistSlider, _normalDistNum.Value, ref _normalSliderMax, allowNegative: true);
            _suppressEvents = false;
            EmitChanged();
        };

        _continuity.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            UpdateVDegreeBounds();
            _suppressEvents = false;
            EmitChanged();
        };

        // Form Factor slider [10..200] <-> stepper [0.10..2.00]
        _formFactorSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _formFactorNum.Value = System.Math.Clamp(_formFactorSlider.Value / 100.0, 0.10, 2.00);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _formFactorSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _formFactorNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _formFactorSlider.Value = System.Math.Clamp((int)System.Math.Round(_formFactorNum.Value * 100.0), _formFactorSlider.MinValue, _formFactorSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        _startFlow.SelectedIndexChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _endFlow.SelectedIndexChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _trimType.SelectedIndexChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };

        _outputType.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _bezierCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _explicitControlCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _uDegNum.ValueChanged += (_, _) => { if (!_suppressEvents) EmitStepperChanged(); };
        _uSpansNum.ValueChanged += (_, _) => { if (!_suppressEvents) EmitStepperChanged(); };
        _vDegNum.ValueChanged += (_, _) => { if (!_suppressEvents) EmitStepperChanged(); };
        _vSpansNum.ValueChanged += (_, _) => { if (!_suppressEvents) EmitStepperChanged(); };

        _showCvHullCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _dragUpdate.SelectedIndexChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _dragSensSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _dragSensNum.Value = _dragSensSlider.Value;
            _suppressEvents = false;
            EmitChanged();
        };
        _dragSensNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _dragSensSlider.Value = System.Math.Clamp((int)System.Math.Round(_dragSensNum.Value), 0, 100);
            _suppressEvents = false;
            EmitStepperChanged();
        };
        _createHistoryCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };

        // 500ms UITimer typing debounce on every NumericStepper
        foreach (var stepper in _allSteppers)
        {
            stepper.KeyDown += (_, e) =>
            {
                if (e.Key == Keys.Enter)
                {
                    e.Handled = true;
                    FlushPendingStepperCommit();
                    return;
                }
                _stepperTypingActive = true;
            };
            stepper.LostFocus += (_, _) => FlushPendingStepperCommit();
        }
    }

    public void SyncFromDefinition(
        AcceleratedSurfaceDefinition def,
        bool? canFlipLengthSide = null,
        bool? isClosedLoop = null)
    {
        if (canFlipLengthSide.HasValue)
            _canFlipLengthSide = canFlipLengthSide.Value;
        if (isClosedLoop.HasValue)
            _isClosedLoop = isClosedLoop.Value;

        _suppressEvents = true;
        try
        {
            _definition = def.Clone();
            var p = _definition.Parameters;

            // Guard capability clamping with _preSelectionMode so saved negative Length preferences are preserved before picking.
            bool allowFlip = _preSelectionMode || _canFlipLengthSide;
            UpdateLengthBoundsAndFlipState();
            double len = allowFlip ? p.Length : System.Math.Abs(p.Length);
            if (System.Math.Abs(len) < MinLengthMag)
                len = len < 0.0 && allowFlip ? -MinLengthMag : MinLengthMag;
            _lengthNum.Value = System.Math.Clamp(len, _lengthNum.MinValue, _lengthNum.MaxValue);
            SyncAdaptiveSignedSlider(_lengthSlider, _lengthNum.Value, ref _lengthSliderMax, allowNegative: allowFlip);

            _normalDistNum.Value = System.Math.Clamp(p.NormalDistance, MinNormalDist, MaxNormalDist);
            SyncAdaptiveSignedSlider(_normalDistSlider, _normalDistNum.Value, ref _normalSliderMax, allowNegative: true);

            _continuity.SelectedIndex = ContinuityToIndex(p.Continuity);
            UpdateVDegreeBounds();

            double ff = p.EffectiveFormFactor;
            _formFactorNum.Value = ff;
            _formFactorSlider.Value = System.Math.Clamp((int)System.Math.Round(ff * 100.0), _formFactorSlider.MinValue, _formFactorSlider.MaxValue);

            _startFlow.SelectedIndex = (int)p.StartFlow;
            _endFlow.SelectedIndex = (int)p.EndFlow;
            _trimType.SelectedIndex = (int)_definition.TrimType;

            _outputType.SelectedIndex = (int)p.OutputType;
            _bezierCheck.Checked = p.BezierSurfaces;
            _explicitControlCheck.Checked = p.ExplicitControl;
            _uDegNum.Value = p.EffectiveUDegree;
            _uSpansNum.Value = p.EffectiveUSpans;
            _vDegNum.Value = System.Math.Clamp(p.EffectiveVDegree, _vDegNum.MinValue, _vDegNum.MaxValue);
            _vSpansNum.Value = p.EffectiveVSpans;

            _showCvHullCheck.Checked = _definition.ShowControlPolygon;
            _dragUpdate.SelectedIndex = (int)_definition.DragUpdate;
            _dragSensNum.Value = System.Math.Clamp(_definition.DragSensitivity, 0.0, 100.0);
            _dragSensSlider.Value = System.Math.Clamp((int)System.Math.Round(_dragSensNum.Value), 0, 100);
            _createHistoryCheck.Checked = _definition.AutoUpdateHistory;

            UpdateConditionalVisibility();
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    /// <summary>
    /// Lightweight 60fps UI sync updating only Length, Normal Distance, and Form Factor during viewport drags.
    /// </summary>
    public void SyncDragValuesOnly(AcceleratedSurfaceDefinition def)
    {
        _suppressEvents = true;
        try
        {
            _definition.Parameters = def.Parameters;
            var p = def.Parameters;
            bool allowFlip = _preSelectionMode || _canFlipLengthSide;

            double len = allowFlip ? p.Length : System.Math.Abs(p.Length);
            _lengthNum.Value = System.Math.Clamp(len, _lengthNum.MinValue, _lengthNum.MaxValue);
            SyncAdaptiveSignedSlider(_lengthSlider, _lengthNum.Value, ref _lengthSliderMax, allowNegative: allowFlip);

            _normalDistNum.Value = System.Math.Clamp(p.NormalDistance, MinNormalDist, MaxNormalDist);
            SyncAdaptiveSignedSlider(_normalDistSlider, _normalDistNum.Value, ref _normalSliderMax, allowNegative: true);

            double ff = p.EffectiveFormFactor;
            _formFactorNum.Value = ff;
            _formFactorSlider.Value = System.Math.Clamp((int)System.Math.Round(ff * 100.0), _formFactorSlider.MinValue, _formFactorSlider.MaxValue);
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    public NumericStepper? GetFocusedNumericStepper()
    {
        foreach (var stepper in _allSteppers)
        {
            if (stepper.HasFocus || ControlWindowPrimitives.GetWpfBoolProperty(stepper.ControlObject, "IsKeyboardFocusWithin"))
                return stepper;
        }
        return null;
    }

    public void RestoreNumericStepperFocus(NumericStepper? stepper)
    {
        if (stepper is not null && Visible)
            stepper.Focus();
    }

    public void UpdateUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    public void UpdateDiagnostics(RhinoAcceleratedSurfaceOutput? output, string? error, double modelTol)
    {
        if (output is null || !string.IsNullOrEmpty(error))
        {
            _statusLabel.TextColor = Color.FromArgb(200, 45, 45);
            _statusLabel.Text = "Accelerated Surface Error";
            _diagnosticsLabel.TextColor = Color.FromArgb(200, 45, 45);
            _diagnosticsLabel.Text = error ?? "Failed to solve Accelerated Surface.";
            return;
        }

        var core = output.CoreResult;
        var m = core.WorstContinuityMetrics;
        var target = _definition.Parameters.Continuity;
        bool contPass = CheckContinuityPass(target, m, modelTol);
        bool hasWarning = output.HasSelfIntersection || output.HasFaceBoundaryOverflow || !string.IsNullOrEmpty(output.WarningMessage);

        if (output.HasSelfIntersection)
        {
            _statusLabel.TextColor = Color.FromArgb(215, 115, 15);
            _statusLabel.Text = "Warning: Offset Self-Intersection";
        }
        else if (!contPass)
        {
            _statusLabel.TextColor = Color.FromArgb(205, 95, 25);
            _statusLabel.Text = $"Continuity Check: {target} Fail";
        }
        else if (hasWarning)
        {
            _statusLabel.TextColor = Color.FromArgb(205, 125, 15);
            _statusLabel.Text = "Solved (with warnings)";
        }
        else
        {
            _statusLabel.TextColor = Color.FromArgb(30, 145, 75);
            _statusLabel.Text = $"Solved — {target} Pass";
        }

        string contStr = $"Check {target}: {(contPass ? "✓" : "✗")} G0 {m.MaxPositionError:F4} · G1 {m.MaxTangentAngleDeg:F2}°";
        if (target >= ContinuityOrder.G2)
            contStr += $" · G2 {m.MaxCurvatureAliasError:F4}";
        if (target >= ContinuityOrder.G3)
            contStr += $" · G3 {m.MaxCurvatureRateError:F4}";

        string diag = $"{output.Breps.Count} surf · U deg {core.MaxUDegree} ({core.MaxUSpans} sp) · V deg {core.MaxVDegree} ({core.MaxVSpans} sp)\n{contStr}";
        if (core.MaxInputEdgeG0Error > System.Math.Max(modelTol * 2.0, 1e-3))
            diag += $"\nFree edge G0: {core.MaxInputEdgeG0Error:F4}";
        if (!string.IsNullOrEmpty(output.WarningMessage))
            diag += $"\n⚠ {output.WarningMessage}";

        _diagnosticsLabel.TextColor = hasWarning || !contPass
            ? Color.FromArgb(190, 110, 15)
            : ControlWindowPrimitives.MutedTextColor;
        _diagnosticsLabel.Text = diag;
    }

    public static bool CheckContinuityPass(
        ContinuityOrder target,
        BoundaryContinuityMetrics m,
        double modelTol)
    {
        double posTol = System.Math.Max(modelTol, 1e-3);
        bool g0Ok = m.MaxPositionError <= posTol;
        bool g1Ok = m.MaxTangentAngleDeg <= 0.1;
        bool g2Ok = m.MaxCurvatureAliasError <= 0.05;
        bool g3Ok = m.MaxCurvatureRateError <= 0.05;

        return target switch
        {
            ContinuityOrder.G1 => g0Ok && g1Ok,
            ContinuityOrder.G3 => g0Ok && g1Ok && g2Ok && g3Ok,
            _ => g0Ok && g1Ok && g2Ok
        };
    }

    /// <summary>
    /// Updates capability-dependent UI state (Flip Side availability, signed Length bounds, and closed-loop flow visibility)
    /// without disturbing focus when capabilities have not changed.
    /// </summary>
    public void UpdateCapabilities(bool canFlipLengthSide, bool isClosedLoop, double currentLength)
    {
        if (_canFlipLengthSide == canFlipLengthSide && _isClosedLoop == isClosedLoop)
            return;

        _canFlipLengthSide = canFlipLengthSide;
        _isClosedLoop = isClosedLoop;

        _suppressEvents = true;
        try
        {
            bool allowFlip = _preSelectionMode || _canFlipLengthSide;
            UpdateLengthBoundsAndFlipState();
            UpdateConditionalVisibility();

            double len = allowFlip ? currentLength : System.Math.Abs(currentLength);
            if (System.Math.Abs(len) < MinLengthMag)
                len = len < 0.0 && allowFlip ? -MinLengthMag : MinLengthMag;
            _lengthNum.Value = System.Math.Clamp(len, _lengthNum.MinValue, _lengthNum.MaxValue);
            SyncAdaptiveSignedSlider(_lengthSlider, _lengthNum.Value, ref _lengthSliderMax, allowNegative: allowFlip);
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    private void UpdateLengthBoundsAndFlipState()
    {
        bool allowFlip = _preSelectionMode || _canFlipLengthSide;
        _lengthNum.MinValue = allowFlip ? -MaxLengthMag : MinLengthMag;
        _lengthNum.MaxValue = MaxLengthMag;
        _lengthSlider.MinValue = allowFlip ? -1000 : 10;
        _lengthSlider.MaxValue = 1000;
        _flipSideBtn.Enabled = allowFlip;
        _flipSideBtn.Visible = true;
    }

    private void UpdateVDegreeBounds()
    {
        var cont = IndexToContinuity(_continuity.SelectedIndex);
        int minVDeg = cont switch
        {
            ContinuityOrder.G1 => 2,
            ContinuityOrder.G3 => 4,
            _ => 3
        };
        _vDegNum.MinValue = minVDeg;
        if (_vDegNum.Value < minVDeg)
            _vDegNum.Value = minVDeg;
    }

    private void UpdateConditionalVisibility()
    {
        _flowPanel.Visible = !_isClosedLoop;
        _flowPanel.Enabled = !_isClosedLoop;

        bool multiSurf = _outputType.SelectedIndex == (int)BlendOutputType.MultipleSurfaces;
        _bezierPanel.Visible = multiSurf;
        _bezierCheck.Enabled = multiSurf;

        _explicitPanel.Visible = _explicitControlCheck.Checked == true;
    }

    private AcceleratedSurfaceDefinition ReadDefinitionFromUi()
    {
        var updated = _definition.Clone();
        var cont = IndexToContinuity(_continuity.SelectedIndex);
        bool allowFlip = _preSelectionMode || _canFlipLengthSide;
        double len = _lengthNum.Value;
        if (!allowFlip)
            len = System.Math.Max(MinLengthMag, System.Math.Abs(len));
        else if (System.Math.Abs(len) < MinLengthMag)
            len = len < 0.0 ? -MinLengthMag : MinLengthMag;

        var outputType = (BlendOutputType)System.Math.Clamp(_outputType.SelectedIndex, 0, 1);
        bool isMultiple = outputType == BlendOutputType.MultipleSurfaces;

        updated.Parameters = updated.Parameters with
        {
            Length = len,
            NormalDistance = _normalDistNum.Value,
            Continuity = cont,
            FormFactor = System.Math.Clamp(_formFactorNum.Value, 0.10, 2.00),
            StartFlow = (AcceleratedFlowMode)System.Math.Clamp(_startFlow.SelectedIndex, 0, 2),
            EndFlow = (AcceleratedFlowMode)System.Math.Clamp(_endFlow.SelectedIndex, 0, 2),
            OutputType = outputType,
            BezierSurfaces = isMultiple && _bezierCheck.Checked == true,
            ExplicitControl = _explicitControlCheck.Checked == true,
            UDegree = System.Math.Clamp((int)System.Math.Round(_uDegNum.Value), 1, 9),
            USpans = System.Math.Clamp((int)System.Math.Round(_uSpansNum.Value), 1, 32),
            VDegree = System.Math.Clamp((int)System.Math.Round(_vDegNum.Value), 2, 9),
            VSpans = System.Math.Clamp((int)System.Math.Round(_vSpansNum.Value), 1, 16)
        };

        updated.TrimType = (AcceleratedTrimType)System.Math.Clamp(_trimType.SelectedIndex, 0, 2);
        updated.ShowControlPolygon = _showCvHullCheck.Checked == true;
        updated.DragUpdate = (DragUpdateMode)System.Math.Clamp(_dragUpdate.SelectedIndex, 0, 2);
        updated.DragSensitivity = System.Math.Clamp(_dragSensNum.Value, 0.0, 100.0);
        updated.AutoUpdateHistory = _createHistoryCheck.Checked == true;
        return updated;
    }

    private void EmitChanged()
    {
        _definition = ReadDefinitionFromUi();
        ParametersChanged?.Invoke(_definition.Clone());
    }

    private void EmitSliderDragging()
    {
        _definition = ReadDefinitionFromUi();
        _sliderSettleGuard.NotifyDragTick();
        SliderDragging?.Invoke(_definition.Clone());
    }

    private void CompleteSliderDrag()
    {
        SliderDragCompleted?.Invoke();
    }

    private void EmitStepperChanged()
    {
        if (_stepperTypingActive)
        {
            _pendingStepperCommit = true;
            _stepperCommitTimer.Stop();
            _stepperCommitTimer.Start();
            return;
        }
        EmitChanged();
    }

    private void FlushPendingStepperCommit()
    {
        _stepperCommitTimer.Stop();
        _stepperTypingActive = false;
        if (_pendingStepperCommit)
        {
            _pendingStepperCommit = false;
            EmitChanged();
        }
    }

    private static void SyncAdaptiveSignedSlider(
        Slider slider,
        double value,
        ref double currentMax,
        bool allowNegative)
    {
        double mag = System.Math.Abs(value);
        if (mag > currentMax * 0.92)
            currentMax = System.Math.Max(mag * 1.6, 10.0);
        else if (mag < currentMax * 0.15 && currentMax > 50.0)
            currentMax = System.Math.Max(mag * 4.0, 25.0);

        double signed = allowNegative ? value : mag;
        int pos = (int)System.Math.Round((signed / currentMax) * 1000.0);
        slider.Value = System.Math.Clamp(pos, slider.MinValue, slider.MaxValue);
    }

    private static int ContinuityToIndex(ContinuityOrder order) => order switch
    {
        ContinuityOrder.G1 => 0,
        ContinuityOrder.G3 => 2,
        _ => 1
    };

    private static ContinuityOrder IndexToContinuity(int index) => index switch
    {
        0 => ContinuityOrder.G1,
        2 => ContinuityOrder.G3,
        _ => ContinuityOrder.G2
    };

    protected override void OnClosed(EventArgs e)
    {
        _sliderSettleGuard.Dispose();
        _stepperCommitTimer.Stop();
        _stepperCommitTimer.Dispose();
        base.OnClosed(e);
    }
}
