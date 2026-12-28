using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact 2-tab (Symmetry / Options) 320px modeless Alias-style Control Window
/// for Surface &amp; Curve Symmetry Plane Align.
/// </summary>
public sealed class FreeformSymmetryAlignDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 320;
    private const int BaseClientHeight = 490;
    private const int ScaleSliderMinInt = -1000;
    private const int ScaleSliderMaxInt = 1000;

    private sealed class ScaleRowBinding
    {
        public required Label Label { get; init; }
        public required Control RowContainer { get; init; }
        public required Slider Slider { get; init; }
        public required NumericStepper Stepper { get; init; }
        public double SliderMinVal { get; set; } = -2.5;
        public double SliderMaxVal { get; set; } = 3.5;
        public double CurrentBaseArm { get; set; } = 1.0;
        public double StoredScale { get; set; } = 1.0;
    }

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private bool _hasBaseArms;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _applyBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;
        _pickPlaneBtn.Enabled = !active;

        if (active)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select surface natural edge or curve end";
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
        }
        else
        {
            _statusLabel.TextColor = SystemColors.ControlText;
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _pickPlaneBtn.Enabled = true;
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

    public SymmetryAlignDefinition GetCurrentDefinitionSnapshot()
    {
        SyncDefinitionFromControls();
        return _definition.Clone();
    }
    private bool _isDraggingScaleSlider;
    private readonly bool _isCurve;
    private AlignBaseArmLengths _baseArmLengths = new(1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0);
    private SymmetryAlignDefinition _definition;
    private readonly SliderSettleGuard _sliderSettleGuard;

    // --- Tab 1: Symmetry ---
    private readonly CheckBox _showSymmetryPlaneCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Plane",
        "Toggle translucent symmetry reference plane display in the viewport");
    private readonly DropDown _planeSource = ControlWindowPrimitives.CreateCompactDropDown(
        "World XZ (Y=0)", "World YZ (X=0)", "World XY (Z=0)", "CPlane", "Picked Plane");
    private readonly Button _pickPlaneBtn = ControlWindowPrimitives.CreateButton(
        "Pick Plane...", 78, "Pick a planar surface in the document or define a plane by 3 points");
    private readonly Label _planeReadoutLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        Wrap = WrapMode.Word
    };

    private readonly DropDown _continuity = ControlWindowPrimitives.CreateContinuityDropDown();
    private readonly CheckBox _projectForPosition = ControlWindowPrimitives.CreateCheckBox(
        "Project For Position",
        "Orthogonally project boundary CVs onto the symmetry plane");
    private readonly CheckBox _lockPositionRow = ControlWindowPrimitives.CreateCheckBox(
        "Lock Position Row",
        "Keep boundary CV row (Row 0) frozen while aligning G1/G2/G3 interior rows");
    private readonly CheckBox _mirrorPreviewCheck = ControlWindowPrimitives.CreateCheckBox(
        "Mirror Preview",
        "Display a live mirrored preview across the symmetry plane");

    // Blending
    private readonly CheckBox _blendingCheck = ControlWindowPrimitives.CreateCheckBox(
        "Blending",
        "Propagate smooth falloff across extra interior CV rows");
    private readonly Panel _blendingPanel = new();
    private readonly NumericStepper _extraCvRows = ControlWindowPrimitives.CreateStepper(0, 16, 1, 0, 52, "Extra interior CV rows inside blending band");
    private readonly Slider _blendFactorSlider = ControlWindowPrimitives.CreateSmoothSlider(-100, 100, 50);
    private readonly NumericStepper _blendFactorNum = ControlWindowPrimitives.CreateStepper(-1.00, 1.00, 0.05, 2, 56, "0 = linear falloff, >0 = faster decay inward");
    private readonly DropDown _oppositeEdgeLock = ControlWindowPrimitives.CreateCompactDropDown(
        "Free", "G0 Position", "G1 Tangent", "G2 Curvature", "G3 Curvature");

    // Explicit Control
    private readonly CheckBox _explicitControlCheck = ControlWindowPrimitives.CreateCheckBox(
        "Explicit Control",
        "Keep explicit degree and span counts");
    private readonly Panel _explicitPanel = new();
    private readonly NumericStepper _uDegree = ControlWindowPrimitives.CreateStepper(1, 11, 1, 0, 44, "Degree");
    private readonly NumericStepper _uSpans = ControlWindowPrimitives.CreateStepper(1, 32, 1, 0, 44, "Spans");
    private readonly NumericStepper _vDegree = ControlWindowPrimitives.CreateStepper(1, 11, 1, 0, 44, "V Degree");
    private readonly NumericStepper _vSpans = ControlWindowPrimitives.CreateStepper(1, 32, 1, 0, 44, "V Spans");
    private readonly NumericStepper _fairingNum = ControlWindowPrimitives.CreateStepper(0.000, 0.050, 0.002, 3, 60, "Control-net fairing weight");

    // CV Adjustment (Scale / Plan A true length)
    private readonly Panel _scalePanel = new();
    private readonly CheckBox _alignStartEndTogether = ControlWindowPrimitives.CreateCheckBox(
        "Align Start/End Together",
        "Synchronize start and end tangent, curvature, and G3 scale controls");
    private readonly Label _startTanLabel;
    private readonly Label _endTanLabel = ControlWindowPrimitives.MakeLeftLabel("End Tan", 56);
    private readonly Slider _startTanSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _startTanNum = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 64, "Tangent arm length");
    private readonly Slider _endTanSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _endTanNum = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 64, "End tangent arm length");

    private readonly Panel _g2ScalePanel = new();
    private readonly CheckBox _autoScaleG2 = ControlWindowPrimitives.CreateCheckBox(
        "AutoScale G2",
        "Proportionally scale G2 row when adjusting tangent arm");
    private readonly Label _startCurvLabel;
    private readonly Label _endCurvLabel = ControlWindowPrimitives.MakeLeftLabel("End G2", 56);
    private readonly Slider _startCurvSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _startCurvNum = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 64, "G2 arm length");
    private readonly Slider _endCurvSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _endCurvNum = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 64, "End G2 arm length");

    private readonly Panel _g3ScalePanel = new();
    private readonly CheckBox _autoScaleG3 = ControlWindowPrimitives.CreateCheckBox(
        "AutoScale G3",
        "Proportionally scale G3 row when adjusting tangent or G2 arm (mutually exclusive with AutoScale G2)");
    private readonly Label _startG3Label;
    private readonly Label _endG3Label = ControlWindowPrimitives.MakeLeftLabel("End G3", 56);
    private readonly Slider _startG3Slider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _startG3Num = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 64, "G3 arm length");
    private readonly Slider _endG3Slider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _endG3Num = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 64, "End G3 arm length");

    private ScaleRowBinding _startTanRow = null!;
    private ScaleRowBinding _endTanRow = null!;
    private ScaleRowBinding _startCurvRow = null!;
    private ScaleRowBinding _endCurvRow = null!;
    private ScaleRowBinding _startG3Row = null!;
    private ScaleRowBinding _endG3Row = null!;

    // --- Tab 2: Options ---
    private readonly DropDown _continuityCheck = ControlWindowPrimitives.CreateCompactDropDown(
        "Tool Defined", "G0 Position", "G1 Tangent", "G2 Curvature", "G3 Curvature");
    private readonly CheckBox _showDeviationComb = ControlWindowPrimitives.CreateCheckBox(
        "Show Deviation Comb",
        "Draw real-time cross-symmetry G0/G1/G2/G3 deviation comb");
    private readonly Slider _combScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _combScaleNum = ControlWindowPrimitives.CreateStepper(0.0, 10.0, 0.5, 1, 54, "0.0 = Auto-scale; >0 = manual scale");
    private readonly DropDown _g2Metric = ControlWindowPrimitives.CreateCompactDropDown("Alias (0-1)", "Percent (%)");
    private readonly CheckBox _proxyDisplayCheck = ControlWindowPrimitives.CreateCheckBox(
        "Enable Proxy Display",
        "Overlay the original unaligned control hull in translucent green");
    private readonly CheckBox _showCvHullCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show CV Hull",
        "Display the aligned control polygon and CVs");
    private readonly DropDown _dragUpdate = ControlWindowPrimitives.CreateCompactDropDown(
        "Live", "Wireframe on Drag", "On Release");
    private readonly Slider _dragSensSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _dragSensNum = ControlWindowPrimitives.CreateStepper(0, 100, 1, 0, 52, "0 = default speed; higher = finer control (Ctrl = 0.15x)");
    private readonly DropDown _modifyMode = ControlWindowPrimitives.CreateCompactDropDown("In-Place", "Keep Original");
    private readonly CheckBox _createHistoryCheck = ControlWindowPrimitives.CreateCheckBox(
        "Create History",
        "Automatically update when reference plane or input changes");
    private readonly CheckBox _makeNonRationalCheck = ControlWindowPrimitives.CreateCheckBox(
        "Make Non-Rational",
        "Convert weighted rational NURBS input into unweighted non-rational geometry");

    // --- Pinned Footer ---
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Defaults", 56, "Reset parameters to factory defaults");
    private readonly Button _revertBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel without modifying original (Esc)");
    private readonly Button _applyBtn = ControlWindowPrimitives.CreateButton("Apply", 58, "Commit symmetry alignment (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<SymmetryAlignDefinition>? ParametersChanged;
    public event Action<SymmetryAlignDefinition>? SliderDragging;
    public event Action? SliderDragCompleted;
    public event Action? PickPlaneRequested;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? RevertRequested;
    public event Action? ApplyRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformSymmetryAlignDialog(SymmetryAlignDefinition initialDefinition, bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        _isCurve = _definition.IsCurve;
        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);

        _startTanLabel = ControlWindowPrimitives.MakeLeftLabel(_isCurve ? "Tangent" : "Start Tan", 56);
        _startCurvLabel = ControlWindowPrimitives.MakeLeftLabel(_isCurve ? "G2 Arm" : "Start G2", 56);
        _startG3Label = ControlWindowPrimitives.MakeLeftLabel(_isCurve ? "G3 Arm" : "Start G3", 56);

        _allDropDowns =
        [
            _planeSource, _continuity, _oppositeEdgeLock,
            _continuityCheck, _g2Metric, _dragUpdate, _modifyMode
        ];
        _allSteppers =
        [
            _extraCvRows, _blendFactorNum,
            _uDegree, _uSpans, _vDegree, _vSpans, _fairingNum,
            _startTanNum, _endTanNum, _startCurvNum, _endCurvNum, _startG3Num, _endG3Num,
            _combScaleNum, _dragSensNum
        ];
        _allSpaceControls =
        [
            _showSymmetryPlaneCheck, _projectForPosition, _lockPositionRow, _mirrorPreviewCheck,
            _blendingCheck, _explicitControlCheck, _alignStartEndTogether,
            _autoScaleG2, _autoScaleG3,
            _showDeviationComb, _proxyDisplayCheck, _showCvHullCheck, _createHistoryCheck, _makeNonRationalCheck
        ];
        _allButtons =
        [
            _pickPlaneBtn, _undoBtn, _redoBtn, _resetBtn, _revertBtn, _applyBtn
        ];

        string kindLabel = _isCurve ? "Curve" : "Surface";
        Title = isEditMode ? $"Symmetry Align {kindLabel} (Edit)" : $"Symmetry Align ({kindLabel})";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;
        _applyBtn.Text = isEditMode ? "Update" : "Apply";
        _modifyMode.Enabled = !isEditMode;

        BuildLayout();
        WireEvents();
        SyncFromDefinition(_definition);
        ApplyAdaptiveSizeAndLocation("SymmetryAlign", BaseClientWidth, BaseClientHeight);
    }

    private void BuildLayout()
    {
        var tabs = new TabControl
        {
            Pages =
            {
                BuildSymmetryTab(),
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

    private TabPage BuildSymmetryTab()
    {
        var stack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 4,
            Padding = new Padding(5, 5, 5, 5)
        };

        // 1. Symmetry Plane (header + inline Show Plane toggle)
        var planeHeaderRow = new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeSectionHeader("Symmetry Plane"), true),
                    new TableCell(_showSymmetryPlaneCheck, false))
            }
        };
        stack.Items.Add(planeHeaderRow);
        stack.Items.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_planeSource, true),
                    new TableCell(_pickPlaneBtn, false))
            }
        });
        stack.Items.Add(_planeReadoutLabel);

        // 2. Continuity & Options
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Align Options"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Continuity", _continuity, 68));
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_projectForPosition, _lockPositionRow));
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_mirrorPreviewCheck, _blendingCheck));
        stack.Items.Add(_explicitControlCheck);

        // 3. Blending Options
        _blendingPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Blending Options"),
                ControlWindowPrimitives.MakeLabeledRow(_isCurve ? "Extra CVs" : "Extra Rows", _extraCvRows, 68, stretchControl: false),
                ControlWindowPrimitives.MakeSliderRow("Blend Fact.", _blendFactorSlider, _blendFactorNum, 60),
                ControlWindowPrimitives.MakeLabeledRow("Opp. Lock", _oppositeEdgeLock, 68)
            }
        };
        stack.Items.Add(_blendingPanel);

        // 4. Explicit Control
        Control degreeSpanRow = _isCurve
            ? new TableLayout
            {
                Spacing = new Size(3, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(ControlWindowPrimitives.MakeLeftLabel("Deg / Sp", 56), false),
                        new TableCell(_uDegree, false),
                        new TableCell(ControlWindowPrimitives.MakeCenteredMutedLabel("/", 8), false),
                        new TableCell(_uSpans, false),
                        new TableCell(null, true))
                }
            }
            : new TableLayout
            {
                Spacing = new Size(3, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(ControlWindowPrimitives.MakeBoldLabel("U", 12), false),
                        new TableCell(_uDegree, false),
                        new TableCell(ControlWindowPrimitives.MakeCenteredMutedLabel("/", 8), false),
                        new TableCell(_uSpans, false),
                        new TableCell(null, true),
                        new TableCell(ControlWindowPrimitives.MakeBoldLabel("V", 12), false),
                        new TableCell(_vDegree, false),
                        new TableCell(ControlWindowPrimitives.MakeCenteredMutedLabel("/", 8), false),
                        new TableCell(_vSpans, false))
                }
            };

        _explicitPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Explicit Control"),
                degreeSpanRow,
                ControlWindowPrimitives.MakeLabeledRow("Fairing", _fairingNum, 56, stretchControl: false)
            }
        };
        stack.Items.Add(_explicitPanel);

        // 5. CV Adjustment (Scale / True Length)
        Control startTanRowCtrl = MakeScaleSliderRow(_startTanLabel, _startTanSlider, _startTanNum);
        Control endTanRowCtrl = MakeScaleSliderRow(_endTanLabel, _endTanSlider, _endTanNum);
        Control startCurvRowCtrl = MakeScaleSliderRow(_startCurvLabel, _startCurvSlider, _startCurvNum);
        Control endCurvRowCtrl = MakeScaleSliderRow(_endCurvLabel, _endCurvSlider, _endCurvNum);
        Control startG3RowCtrl = MakeScaleSliderRow(_startG3Label, _startG3Slider, _startG3Num);
        Control endG3RowCtrl = MakeScaleSliderRow(_endG3Label, _endG3Slider, _endG3Num);

        _startTanRow = new ScaleRowBinding { Label = _startTanLabel, RowContainer = startTanRowCtrl, Slider = _startTanSlider, Stepper = _startTanNum };
        _endTanRow = new ScaleRowBinding { Label = _endTanLabel, RowContainer = endTanRowCtrl, Slider = _endTanSlider, Stepper = _endTanNum };
        _startCurvRow = new ScaleRowBinding { Label = _startCurvLabel, RowContainer = startCurvRowCtrl, Slider = _startCurvSlider, Stepper = _startCurvNum };
        _endCurvRow = new ScaleRowBinding { Label = _endCurvLabel, RowContainer = endCurvRowCtrl, Slider = _endCurvSlider, Stepper = _endCurvNum };
        _startG3Row = new ScaleRowBinding { Label = _startG3Label, RowContainer = startG3RowCtrl, Slider = _startG3Slider, Stepper = _startG3Num };
        _endG3Row = new ScaleRowBinding { Label = _endG3Label, RowContainer = endG3RowCtrl, Slider = _endG3Slider, Stepper = _endG3Num };

        _g2ScalePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items = { _autoScaleG2, startCurvRowCtrl, endCurvRowCtrl }
        };

        _g3ScalePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items = { _autoScaleG3, startG3RowCtrl, endG3RowCtrl }
        };

        var scaleStack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2)
        };
        scaleStack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("CV Adjustment (Scale)"));
        if (!_isCurve)
            scaleStack.Items.Add(_alignStartEndTogether);
        scaleStack.Items.Add(startTanRowCtrl);
        scaleStack.Items.Add(endTanRowCtrl);
        scaleStack.Items.Add(_g2ScalePanel);
        scaleStack.Items.Add(_g3ScalePanel);
        _scalePanel.Content = scaleStack;
        stack.Items.Add(_scalePanel);

        return new TabPage
        {
            Text = "Symmetry",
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
            Padding = new Padding(6, 6, 6, 6)
        };

        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Display & Diagnostics"));
        if (!_isCurve)
        {
            stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Check Type", _continuityCheck, 70));
            stack.Items.Add(_showDeviationComb);
            stack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Comb Scale", _combScaleSlider, _combScaleNum, 70));
        }
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("G2 Metric", _g2Metric, 70));
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_proxyDisplayCheck, _showCvHullCheck));
        stack.Items.Add(new Panel { Height = 2 });
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Interaction & Build"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Drag Mode", _dragUpdate, 70));
        stack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Sensitivity", _dragSensSlider, _dragSensNum, 70));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Modify Mode", _modifyMode, 70));
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_createHistoryCheck, _makeNonRationalCheck));
        stack.Items.Add(tipLabel);

        return new TabPage
        {
            Text = "Options",
            Content = ControlWindowPrimitives.CreateVerticalScrollable(stack)
        };
    }

    private void WireEvents()
    {
        _showSymmetryPlaneCheck.CheckedChanged += (_, _) => EmitChanged();
        _planeSource.SelectedIndexChanged += (_, _) => EmitChanged();
        _pickPlaneBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); PickPlaneRequested?.Invoke(); };
        _continuity.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _projectForPosition.CheckedChanged += (_, _) => EmitChanged();
        _lockPositionRow.CheckedChanged += (_, _) => EmitChanged();
        _mirrorPreviewCheck.CheckedChanged += (_, _) => EmitChanged();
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

        _extraCvRows.ValueChanged += (_, _) => EmitChanged();
        BindSliderAndStepper(_blendFactorSlider, _blendFactorNum, 100.0);
        _oppositeEdgeLock.SelectedIndexChanged += (_, _) => EmitChanged();

        _uDegree.ValueChanged += (_, _) => EmitChanged();
        _uSpans.ValueChanged += (_, _) => EmitChanged();
        _vDegree.ValueChanged += (_, _) => EmitChanged();
        _vSpans.ValueChanged += (_, _) => EmitChanged();
        _fairingNum.ValueChanged += (_, _) => EmitChanged();

        _alignStartEndTogether.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_alignStartEndTogether.Checked == true)
            {
                _suppressEvents = true;
                _endTanRow.StoredScale = _startTanRow.StoredScale;
                _endCurvRow.StoredScale = _startCurvRow.StoredScale;
                _endG3Row.StoredScale = _startG3Row.StoredScale;
                RefreshScaleRows();
                _suppressEvents = false;
            }
            UpdateConditionalVisibility();
            EmitChanged();
        };

        bool ScalesLinked() => _isCurve || _alignStartEndTogether.Checked == true;
        BindScaleRow(_startTanRow, _endTanRow, ScalesLinked);
        BindScaleRow(_endTanRow, _startTanRow, ScalesLinked);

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
        BindScaleRow(_startCurvRow, _endCurvRow, ScalesLinked);
        BindScaleRow(_endCurvRow, _startCurvRow, ScalesLinked);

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
        BindScaleRow(_startG3Row, _endG3Row, ScalesLinked);
        BindScaleRow(_endG3Row, _startG3Row, ScalesLinked);

        _continuityCheck.SelectedIndexChanged += (_, _) => EmitChanged();
        _showDeviationComb.CheckedChanged += (_, _) => EmitChanged();
        BindSliderAndStepper(_combScaleSlider, _combScaleNum, 10.0);
        _g2Metric.SelectedIndexChanged += (_, _) => EmitChanged();
        _proxyDisplayCheck.CheckedChanged += (_, _) => EmitChanged();
        _showCvHullCheck.CheckedChanged += (_, _) => EmitChanged();
        _dragUpdate.SelectedIndexChanged += (_, _) => EmitChanged();
        BindSliderAndStepper(_dragSensSlider, _dragSensNum, 1.0);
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

    public void SyncFromDefinition(SymmetryAlignDefinition def, SymmetryPlaneSpec? resolvedPlane = null)
    {
        _isDraggingScaleSlider = false;
        _suppressEvents = true;
        _definition = def.Clone();
        var p = _definition.Parameters;

        _showSymmetryPlaneCheck.Checked = _definition.ShowSymmetryPlane;
        _planeSource.SelectedIndex = System.Math.Clamp((int)p.PlaneSource, 0, 4);
        UpdatePlaneReadout(resolvedPlane ?? p.CustomPlane, p.PlaneSource);

        _continuity.SelectedIndex = System.Math.Clamp((int)p.Continuity, 0, 3);
        _projectForPosition.Checked = p.ProjectForPosition;
        _lockPositionRow.Checked = p.LockPositionRow;
        _mirrorPreviewCheck.Checked = _definition.MirrorPreview;

        _blendingCheck.Checked = p.Blending;
        _extraCvRows.Value = System.Math.Clamp(p.ExtraCvRows, 0, 16);
        SetSliderAndStepper(_blendFactorSlider, _blendFactorNum, p.BlendFactor, 100.0);
        _oppositeEdgeLock.SelectedIndex = System.Math.Clamp(p.OppositeEdgeLock + 1, 0, 4);

        _explicitControlCheck.Checked = p.ExplicitControl;
        if (_isCurve)
        {
            int baseDeg = _definition.BaseCurveSnapshot?.Degree ?? 3;
            int baseSp = _definition.BaseCurveSnapshot?.Spans ?? 1;
            _uDegree.Value = System.Math.Clamp(p.ExplicitUDegree ?? baseDeg, 1, 11);
            _uSpans.Value = System.Math.Clamp(p.ExplicitUSpans ?? baseSp, 1, 32);
        }
        else
        {
            int baseUDeg = _definition.BaseSurfaceSnapshot?.UDegree ?? 3;
            int baseVDeg = _definition.BaseSurfaceSnapshot?.VDegree ?? 3;
            int baseUSp = _definition.BaseSurfaceSnapshot?.USpans ?? 1;
            int baseVSp = _definition.BaseSurfaceSnapshot?.VSpans ?? 1;
            _uDegree.Value = System.Math.Clamp(p.ExplicitUDegree ?? baseUDeg, 1, 11);
            _uSpans.Value = System.Math.Clamp(p.ExplicitUSpans ?? baseUSp, 1, 32);
            _vDegree.Value = System.Math.Clamp(p.ExplicitVDegree ?? baseVDeg, 1, 11);
            _vSpans.Value = System.Math.Clamp(p.ExplicitVSpans ?? baseVSp, 1, 32);
        }
        _fairingNum.Value = System.Math.Clamp(p.FairingWeight, 0.0, 0.05);

        _alignStartEndTogether.Checked = p.AlignStartEndTogether;
        _startTanRow.StoredScale = System.Math.Clamp(p.StartTangentScale, -50.0, 50.0);
        _endTanRow.StoredScale = System.Math.Clamp(p.EffectiveEndTangentScale, -50.0, 50.0);
        _autoScaleG2.Checked = p.EffectiveAutoScaleG2;
        _startCurvRow.StoredScale = System.Math.Clamp(p.StartCurvatureScale, -50.0, 50.0);
        _endCurvRow.StoredScale = System.Math.Clamp(p.EffectiveEndCurvatureScale, -50.0, 50.0);
        _autoScaleG3.Checked = p.EffectiveAutoScaleG3;
        _startG3Row.StoredScale = System.Math.Clamp(p.StartG3Scale, -50.0, 50.0);
        _endG3Row.StoredScale = System.Math.Clamp(p.EffectiveEndG3Scale, -50.0, 50.0);
        RefreshScaleRows();

        _continuityCheck.SelectedIndex = (int)p.ContinuityCheck;
        _showDeviationComb.Checked = _definition.ShowDeviationComb;
        SetSliderAndStepper(_combScaleSlider, _combScaleNum, _definition.CombScale, 10.0);
        _g2Metric.SelectedIndex = (int)_definition.G2Metric;
        _proxyDisplayCheck.Checked = _definition.EnableProxyDisplay;
        _showCvHullCheck.Checked = _definition.ShowControlPolygon;
        _dragUpdate.SelectedIndex = (int)_definition.DragUpdate;
        SetSliderAndStepper(_dragSensSlider, _dragSensNum, _definition.DragSensitivity, 1.0);
        _modifyMode.SelectedIndex = (int)p.ModifyMode;
        _createHistoryCheck.Checked = _definition.CreateHistory;
        _makeNonRationalCheck.Checked = p.MakeNonRational;

        UpdateConditionalVisibility();
        _suppressEvents = false;
    }

    public void UpdatePlaneReadout(SymmetryPlaneSpec plane, SymmetryPlaneSource source)
    {
        Vec3 n = plane.UnitNormal();
        Vec3 o = plane.Origin;
        string tag = source switch
        {
            SymmetryPlaneSource.WorldXZ => "World XZ (Y=0)",
            SymmetryPlaneSource.WorldYZ => "World YZ (X=0)",
            SymmetryPlaneSource.WorldXY => "World XY (Z=0)",
            SymmetryPlaneSource.CPlane => "Active CPlane",
            _ => "Picked Plane"
        };
        _planeReadoutLabel.Text = $"{tag} · O({o.X:F1},{o.Y:F1},{o.Z:F1}) N({n.X:F2},{n.Y:F2},{n.Z:F2})";
    }

    public void UpdateUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    public void UpdateDiagnostics(SymmetryAlignSolveOutput? output, double modelAbsoluteTolerance)
    {
        if (output is null || !output.Success)
        {
            _statusLabel.Text = "Symmetry align failed";
            _diagnosticsLabel.Text = output?.ErrorMessage ?? "Unable to solve symmetry alignment.";
            return;
        }

        if (output.HandleAnchors is { } anchors)
            UpdatePlaneReadout(anchors.ResolvedPlane, _definition.Parameters.PlaneSource);

        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);
        var cont = _definition.Parameters.Continuity;
        static string Mark(bool ok) => ok ? "✓" : "✗";

        if (output.IsCurve && output.CurveResult is { Curve: { } crv, Diagnostics: { } cd } cr)
        {
            UpdateBaseArms(new AlignBaseArmLengths(
                cr.BaseArmLengths.Arm01, cr.BaseArmLengths.Arm01, cr.BaseArmLengths.Arm01,
                cr.BaseArmLengths.Arm12, cr.BaseArmLengths.Arm12, cr.BaseArmLengths.Arm12,
                cr.BaseArmLengths.Arm23, cr.BaseArmLengths.Arm23, cr.BaseArmLengths.Arm23));

            string ratTag = crv.IsRational ? " · Rational" : "";
            _statusLabel.Text = $"Curve: Deg {crv.Degree} / {crv.Spans}sp ({crv.ControlPoints.Length} CVs){ratTag}";

            bool g0Ok = cd.PositionError <= g0Tol;
            bool g1Ok = cont < ContinuityOrder.G1 || cd.TangentAngleDeg <= 0.1;
            bool g2Ok = cont < ContinuityOrder.G2 || cd.CurvatureAbsoluteError <= 1e-3 ||
                (_definition.G2Metric == G2MetricMode.AliasNormalized ? cd.CurvatureAliasError <= 0.05 : cd.CurvatureRelativeError <= 0.02);
            bool g3Ok = cont < ContinuityOrder.G3 || cd.CurvatureRateError <= 0.02;
            string g2Text = _definition.G2Metric == G2MetricMode.AliasNormalized
                ? $"{cd.CurvatureAliasError:F3}"
                : $"{cd.CurvatureRelativeError * 100.0:F1}%";

            _diagnosticsLabel.Text = FormatDiagnosticLine(cont, cd.PositionError, g0Ok, cd.TangentAngleDeg, g1Ok, g2Text, g2Ok, cd.CurvatureRateError, g3Ok, Mark, output.Warnings);
            return;
        }

        if (output.SurfaceResult is { Surface: { } srf, Diagnostics: { } sd } sr)
        {
            UpdateBaseArms(sr.BaseArmLengths);

            string ratTag = srf.IsRational ? " · Rational" : "";
            _statusLabel.Text = $"U: Deg {srf.UDegree}/{srf.USpans}sp · V: Deg {srf.VDegree}/{srf.VSpans}sp ({srf.UCount}×{srf.VCount} CVs){ratTag}";

            var m = sd.Metrics;
            bool g0Ok = m.MaxPositionError <= g0Tol;
            bool g1Ok = cont < ContinuityOrder.G1 || m.MaxTangentAngleDeg <= 0.1;
            bool g2Ok = cont < ContinuityOrder.G2 || m.MaxCurvatureAbsoluteError <= 1e-3 ||
                (_definition.G2Metric == G2MetricMode.AliasNormalized ? m.MaxCurvatureAliasError <= 0.05 : m.MaxCurvatureRelativeError <= 0.02);
            bool g3Ok = cont < ContinuityOrder.G3 || m.MaxCurvatureRateError <= 0.02;
            string g2Text = _definition.G2Metric == G2MetricMode.AliasNormalized
                ? $"{m.MaxCurvatureAliasError:F3}"
                : $"{m.MaxCurvatureRelativeError * 100.0:F1}%";

            _diagnosticsLabel.Text = FormatDiagnosticLine(cont, m.MaxPositionError, g0Ok, m.MaxTangentAngleDeg, g1Ok, g2Text, g2Ok, m.MaxCurvatureRateError, g3Ok, Mark, output.Warnings);
        }
    }

    private static string FormatDiagnosticLine(
        ContinuityOrder cont,
        double g0, bool g0Ok,
        double g1, bool g1Ok,
        string g2Text, bool g2Ok,
        double g3, bool g3Ok,
        Func<bool, string> mark,
        IReadOnlyList<string> warnings)
    {
        string line = cont switch
        {
            ContinuityOrder.G0 => $"G0: {g0:F4} {mark(g0Ok)}",
            ContinuityOrder.G1 => $"G0: {g0:F4} {mark(g0Ok)} | G1: {g1:F3}° {mark(g1Ok)}",
            ContinuityOrder.G2 => $"G0: {g0:F4} {mark(g0Ok)} | G1: {g1:F3}° {mark(g1Ok)} | G2: {g2Text} {mark(g2Ok)}",
            _ => $"G0 {g0:F4}{mark(g0Ok)} | G1 {g1:F3}°{mark(g1Ok)} | G2 {g2Text}{mark(g2Ok)} | G3 {g3:F3}{mark(g3Ok)}"
        };

        return warnings.Count > 0 ? $"{line}\n⚠ {warnings[0]}" : line;
    }

    private void UpdateBaseArms(AlignBaseArmLengths next)
    {
        if (next.StartArm01 <= 0.0 || !double.IsFinite(next.StartArm01))
            return;

        bool changed = !_hasBaseArms
            || System.Math.Abs(_baseArmLengths.StartArm01 - next.StartArm01) > 1e-5
            || System.Math.Abs(_baseArmLengths.EndArm01 - next.EndArm01) > 1e-5
            || System.Math.Abs(_baseArmLengths.StartArm12 - next.StartArm12) > 1e-5
            || System.Math.Abs(_baseArmLengths.EndArm12 - next.EndArm12) > 1e-5
            || System.Math.Abs(_baseArmLengths.StartArm23 - next.StartArm23) > 1e-5
            || System.Math.Abs(_baseArmLengths.EndArm23 - next.EndArm23) > 1e-5;

        _baseArmLengths = next;
        _hasBaseArms = true;

        if (changed && !_isDraggingScaleSlider)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            RefreshScaleRows();
            _suppressEvents = prev;
        }
    }

    private void UpdateConditionalVisibility()
    {
        var cont = (ContinuityOrder)System.Math.Clamp(_continuity.SelectedIndex, 0, 3);
        bool g1Plus = cont >= ContinuityOrder.G1;
        bool g2Plus = cont >= ContinuityOrder.G2;
        bool g3Plus = cont >= ContinuityOrder.G3;
        bool together = _isCurve || _alignStartEndTogether.Checked == true;

        _lockPositionRow.Enabled = g1Plus;
        _blendingPanel.Visible = _blendingCheck.Checked == true;
        _explicitPanel.Visible = _explicitControlCheck.Checked == true;
        _scalePanel.Visible = g1Plus;
        _g2ScalePanel.Visible = g2Plus;
        _g3ScalePanel.Visible = g3Plus;

        bool showEndRows = !_isCurve;
        _endTanRow.RowContainer.Visible = showEndRows;
        _endCurvRow.RowContainer.Visible = showEndRows;
        _endG3Row.RowContainer.Visible = showEndRows;

        bool endEnabled = !together;
        _endTanSlider.Enabled = endEnabled;
        _endTanNum.Enabled = endEnabled;
        _endCurvSlider.Enabled = endEnabled;
        _endCurvNum.Enabled = endEnabled;
        _endG3Slider.Enabled = endEnabled;
        _endG3Num.Enabled = endEnabled;
    }

    private void BindScaleRow(ScaleRowBinding row, ScaleRowBinding peer, Func<bool> isLinked)
    {
        row.Slider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _isDraggingScaleSlider = true;
            _suppressEvents = true;
            double displayVal = SliderIntToDisplayValue(row.Slider.Value, row.SliderMinVal, row.SliderMaxVal);
            row.StoredScale = System.Math.Clamp(displayVal / row.CurrentBaseArm, -50.0, 50.0);
            row.Stepper.Value = System.Math.Clamp(displayVal, row.Stepper.MinValue, row.Stepper.MaxValue);
            if (isLinked())
            {
                peer.StoredScale = row.StoredScale;
                ApplyScaleRowVisuals(peer);
            }
            _suppressEvents = false;
            EmitSliderDragging();
        };

        row.Slider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();

        row.Stepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double displayVal = row.Stepper.Value;
            row.StoredScale = System.Math.Clamp(displayVal / row.CurrentBaseArm, -50.0, 50.0);
            row.Slider.Value = DisplayValueToSliderInt(displayVal, row.SliderMinVal, row.SliderMaxVal);
            if (isLinked())
            {
                peer.StoredScale = row.StoredScale;
                ApplyScaleRowVisuals(peer);
            }
            _suppressEvents = false;
            EmitChanged();
        };
    }

    private void RefreshScaleRows()
    {
        ConfigureScaleRow(_startTanRow, _baseArmLengths.StartArm01);
        ConfigureScaleRow(_endTanRow, _baseArmLengths.EndArm01);
        ConfigureScaleRow(_startCurvRow, _baseArmLengths.StartArm12);
        ConfigureScaleRow(_endCurvRow, _baseArmLengths.EndArm12);
        ConfigureScaleRow(_startG3Row, _baseArmLengths.StartArm23);
        ConfigureScaleRow(_endG3Row, _baseArmLengths.EndArm23);
    }

    private static void ConfigureScaleRow(ScaleRowBinding row, double baseArm)
    {
        double arm = System.Math.Max(baseArm, 1e-4);
        row.CurrentBaseArm = arm;
        row.SliderMinVal = -2.5 * arm;
        row.SliderMaxVal = 3.5 * arm;
        row.Stepper.Increment = System.Math.Max(System.Math.Round(arm * 0.05, 3), 0.001);
        ApplyScaleRowVisuals(row);
    }

    private static void ApplyScaleRowVisuals(ScaleRowBinding row)
    {
        double displayVal = row.StoredScale * row.CurrentBaseArm;
        row.Stepper.Value = System.Math.Clamp(displayVal, row.Stepper.MinValue, row.Stepper.MaxValue);
        row.Slider.Value = DisplayValueToSliderInt(displayVal, row.SliderMinVal, row.SliderMaxVal);
    }

    private static int DisplayValueToSliderInt(double displayVal, double minVal, double maxVal)
    {
        double span = System.Math.Max(maxVal - minVal, 1e-9);
        double t = (displayVal - minVal) / span;
        double scaled = ScaleSliderMinInt + t * (ScaleSliderMaxInt - ScaleSliderMinInt);
        return (int)System.Math.Clamp(System.Math.Round(scaled), ScaleSliderMinInt, ScaleSliderMaxInt);
    }

    private static double SliderIntToDisplayValue(int sliderInt, double minVal, double maxVal)
    {
        double t = (double)(sliderInt - ScaleSliderMinInt) / (ScaleSliderMaxInt - ScaleSliderMinInt);
        return minVal + t * (maxVal - minVal);
    }

    private static Control MakeScaleSliderRow(Label label, Slider slider, NumericStepper stepper) => new TableLayout
    {
        Spacing = new Size(4, 0),
        Rows =
        {
            new TableRow(
                new TableCell(label, false),
                new TableCell(slider, true),
                new TableCell(stepper, false))
        }
    };

    private void BindSliderAndStepper(Slider slider, NumericStepper stepper, double scale)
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
        if (_suppressEvents) return;
        SyncDefinitionFromControls();
        _sliderSettleGuard.NotifyDragTick();
        SliderDragging?.Invoke(_definition.Clone());
    }

    private void CompleteSliderDrag()
    {
        _isDraggingScaleSlider = false;
        SyncDefinitionFromControls();
        SliderDragCompleted?.Invoke();
    }

    private void EmitChanged()
    {
        if (_suppressEvents) return;
        SyncDefinitionFromControls();
        ParametersChanged?.Invoke(_definition.Clone());
    }

    private void SyncDefinitionFromControls()
    {
        bool explicitOn = _explicitControlCheck.Checked == true;
        bool together = _isCurve || _alignStartEndTogether.Checked == true;
        bool autoG3 = _autoScaleG3.Checked == true;
        bool autoG2 = !autoG3 && _autoScaleG2.Checked == true;

        _definition.ShowSymmetryPlane = _showSymmetryPlaneCheck.Checked == true;
        _definition.MirrorPreview = _mirrorPreviewCheck.Checked == true;
        _definition.ShowDeviationComb = _showDeviationComb.Checked == true;
        _definition.CombScale = System.Math.Clamp(_combScaleNum.Value, 0.0, 10.0);
        _definition.G2Metric = (G2MetricMode)System.Math.Clamp(_g2Metric.SelectedIndex, 0, 1);
        _definition.EnableProxyDisplay = _proxyDisplayCheck.Checked == true;
        _definition.ShowControlPolygon = _showCvHullCheck.Checked == true;
        _definition.DragUpdate = (DragUpdateMode)System.Math.Clamp(_dragUpdate.SelectedIndex, 0, 2);
        _definition.DragSensitivity = System.Math.Clamp(_dragSensNum.Value, 0.0, 100.0);
        _definition.CreateHistory = _createHistoryCheck.Checked == true;

        _definition.Parameters = _definition.Parameters with
        {
            PlaneSource = (SymmetryPlaneSource)System.Math.Clamp(_planeSource.SelectedIndex, 0, 4),
            Continuity = (ContinuityOrder)System.Math.Clamp(_continuity.SelectedIndex, 0, 3),
            ProjectForPosition = _projectForPosition.Checked == true,
            LockPositionRow = _lockPositionRow.Checked == true,
            ExplicitControl = explicitOn,
            ExplicitUDegree = explicitOn ? (int)System.Math.Round(_uDegree.Value) : null,
            ExplicitUSpans = explicitOn ? (int)System.Math.Round(_uSpans.Value) : null,
            ExplicitVDegree = explicitOn && !_isCurve ? (int)System.Math.Round(_vDegree.Value) : null,
            ExplicitVSpans = explicitOn && !_isCurve ? (int)System.Math.Round(_vSpans.Value) : null,
            FairingWeight = System.Math.Clamp(_fairingNum.Value, 0.0, 0.05),
            Blending = _blendingCheck.Checked == true,
            ExtraCvRows = (int)System.Math.Round(_extraCvRows.Value),
            BlendFactor = System.Math.Clamp(_blendFactorNum.Value, -1.0, 1.0),
            OppositeEdgeLock = System.Math.Clamp(_oppositeEdgeLock.SelectedIndex - 1, -1, 3),
            AlignStartEndTogether = together,
            StartTangentScale = System.Math.Clamp(_startTanRow.StoredScale, -50.0, 50.0),
            EndTangentScale = System.Math.Clamp(together ? _startTanRow.StoredScale : _endTanRow.StoredScale, -50.0, 50.0),
            StartCurvatureScale = System.Math.Clamp(_startCurvRow.StoredScale, -50.0, 50.0),
            EndCurvatureScale = System.Math.Clamp(together ? _startCurvRow.StoredScale : _endCurvRow.StoredScale, -50.0, 50.0),
            StartG3Scale = System.Math.Clamp(_startG3Row.StoredScale, -50.0, 50.0),
            EndG3Scale = System.Math.Clamp(together ? _startG3Row.StoredScale : _endG3Row.StoredScale, -50.0, 50.0),
            AutoScaleG2 = autoG2,
            AutoScaleG3 = autoG3,
            MakeNonRational = _makeNonRationalCheck.Checked == true,
            ModifyMode = (AlignModifyMode)System.Math.Clamp(_modifyMode.SelectedIndex, 0, 1),
            ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(_continuityCheck.SelectedIndex, 0, 4)
        };
    }

    private static void SetSliderAndStepper(Slider slider, NumericStepper stepper, double value, double scale)
    {
        double clamped = System.Math.Clamp(value, stepper.MinValue, stepper.MaxValue);
        stepper.Value = clamped;
        slider.Value = (int)System.Math.Clamp(System.Math.Round(clamped * scale), slider.MinValue, slider.MaxValue);
    }
}
