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
/// Compact 2-tab (Align / Options) modeless Alias 2026-style Control Window for Surface Edge Align.
/// Built on <see cref="AliasControlFormBase"/> and <see cref="ControlWindowPrimitives"/> with
/// pinned structural/continuity diagnostics and Undo/Redo/Reset/Revert/Apply controls.
/// </summary>
public sealed class FreeformAlignDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 336;
    private const int BaseClientHeight = 520;
    private const int ScaleSliderMinInt = -1000;
    private const int ScaleSliderMaxInt = 1000;

    private sealed class ScaleRowBinding
    {
        public required Label Label { get; init; }
        public required Control RowContainer { get; init; }
        public required Slider Slider { get; init; }
        public required NumericStepper Stepper { get; init; }
        public required string TrueLengthLabel { get; init; }
        public required string RatioLabel { get; init; }
        public double SliderMinVal { get; set; } = -2.5;
        public double SliderMaxVal { get; set; } = 3.5;
        public double CurrentBaseArm { get; set; } = 1.0;
        public bool IsRatioMode { get; set; }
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
        _useCosBtn.Enabled = !active;
        _customCvCheck.Enabled = !active;
        _customSmoothBtn.Enabled = !active;
        _customResetBtn.Enabled = !active;

        if (active)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            try
            {
                _masterHasSurface = true;
                var p = _definition.Parameters;
                _continuity.SelectedIndex = (int)p.Continuity;
                _continuity.Enabled = true;
                _alignmentType.SelectedIndex = (int)p.AlignmentType;
                _alignmentType.Enabled = true;
                UpdateConditionalVisibility();
            }
            finally
            {
                _suppressEvents = prev;
            }
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Step 1/2: Select input surface edge or curve end";
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
        }
        else
        {
            _statusLabel.TextColor = SystemColors.ControlText;
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _useCosBtn.Enabled = true;
            _customCvCheck.Enabled = true;
            _customSmoothBtn.Enabled = true;
            _customResetBtn.Enabled = true;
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

    public AlignDefinition GetCurrentDefinitionSnapshot()
    {
        SyncDefinitionFromControls();
        return _definition.Clone();
    }
    private bool _hasBaseArmLengths;
    private bool _isDraggingScaleSlider;
    private AlignBaseArmLengths _baseArmLengths = new(1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0);
    private AlignDefinition _definition;
    private readonly SliderSettleGuard _sliderSettleGuard;

    // --- Tab 1: Align ---
    // 1. Align Options
    private readonly DropDown _continuity = ControlWindowPrimitives.CreateContinuityDropDown();
    private readonly CheckBox _flipTangentCheck = ControlWindowPrimitives.CreateCheckBox(
        "Flip Tan",
        "Reverse cross-boundary tangent departure direction (180° flip across the aligned edge)");
    private readonly CheckBox _lockPositionRow = ControlWindowPrimitives.CreateCheckBox(
        "Lock Position Row",
        "Keep boundary CV row (Row 0) frozen while adjusting G1/G2/G3 interior rows");
    private readonly DropDown _alignmentType = ControlWindowPrimitives.CreateCompactDropDown("Edge", "Project");
    private readonly CheckBox _vectorConstraintCheck = ControlWindowPrimitives.CreateCheckBox(
        "Vector",
        "Constrain interior CV displacement strictly along the projection vector (Edge + Vector mode)");
    private readonly Panel _vectorConstraintPanel = new();
    private readonly CheckBox _shrinkToFitCheck = ControlWindowPrimitives.CreateCheckBox(
        "Shrink to Fit",
        "Clamp projection range to the valid hit interval when the input edge overhangs the target surface");
    private readonly CheckBox _extendCosCheck = ControlWindowPrimitives.CreateCheckBox(
        "Extend COS",
        "Extend projected COS curve to target surface boundaries");
    private readonly CheckBox _noCosCheck = ControlWindowPrimitives.CreateCheckBox(
        "No COS",
        "Skip creating a projected Curve-on-Surface curve on commit (uncheck to add the projected curve)");
    private readonly Button _useCosBtn = ControlWindowPrimitives.CreateButton(
        "Use COS",
        62,
        "Create COS curve and switch to Edge mode for full Edge/Skew/Position Influence controls");
    private readonly Panel _projectOptionsPanel = new();
    private readonly Panel _vectorHostPanel = new();
    private readonly VectorOptionsPanel _vectorPanel;
    private readonly CheckBox _tangentBalance = ControlWindowPrimitives.CreateCheckBox(
        "Tangent Balance",
        "Match cross-boundary tangent arm proportions evenly along the master");
    private readonly CheckBox _blendingCheck = ControlWindowPrimitives.CreateCheckBox(
        "Blending",
        "Propagate smooth falloff across extra interior CV rows");
    private readonly CheckBox _partialCheck = ControlWindowPrimitives.CreateCheckBox(
        "Partial",
        "Align onto a sub-range [Start, End] of the master boundary");
    private readonly CheckBox _explicitControlCheck = ControlWindowPrimitives.CreateCheckBox(
        "Explicit Control",
        "Keep explicit U/V degree and span counts (OFF = auto-match master structure)");
    private readonly Panel _posInfluencePanel = new();
    private readonly Slider _posInfluenceSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _posInfluenceNum = ControlWindowPrimitives.CreateStepper(
        0.00, 1.00, 0.05, 2, 56,
        "0.00 = keep input parameterization; 1.00 = match master parameterization");

    // 2. Blending Options
    private readonly Panel _blendingPanel = new();
    private readonly NumericStepper _extraCvRows = ControlWindowPrimitives.CreateStepper(0, 16, 1, 0, 52, "Extra CV rows inside the blending band");
    private readonly Slider _blendFactorSlider = ControlWindowPrimitives.CreateSmoothSlider(-100, 100, 50);
    private readonly NumericStepper _blendFactorNum = ControlWindowPrimitives.CreateStepper(
        -1.00, 1.00, 0.05, 2, 56,
        "0 = linear falloff, >0 = faster decay inward, <0 = deeper propagation inward");
    private readonly DropDown _oppositeEdgeLock = ControlWindowPrimitives.CreateCompactDropDown(
        "Free", "G0 Position", "G1 Tangent", "G2 Curvature", "G3 Curvature");

    // 3. Explicit Control
    private readonly Panel _explicitPanel = new();
    private readonly NumericStepper _uDegree = ControlWindowPrimitives.CreateStepper(1, 11, 1, 0, 44, "U Degree");
    private readonly NumericStepper _uSpans = ControlWindowPrimitives.CreateStepper(1, 32, 1, 0, 44, "U Spans");
    private readonly NumericStepper _vDegree = ControlWindowPrimitives.CreateStepper(1, 11, 1, 0, 44, "V Degree");
    private readonly NumericStepper _vSpans = ControlWindowPrimitives.CreateStepper(1, 32, 1, 0, 44, "V Spans");
    private readonly NumericStepper _fairingNum = ControlWindowPrimitives.CreateStepper(0.000, 0.050, 0.002, 3, 60, "Control-net fairing weight");
    private readonly CheckBox _optimizeCvLayoutCheck = ControlWindowPrimitives.CreateCheckBox(
        "Optimize CVs",
        "Redistribute CVs smoothly and evenly while preserving G0 (within tolerance) and G1–G3 continuity");

    // 4. Outer Edge
    private readonly Panel _outerEdgePanel = new();
    private readonly CheckBox _alignStartEndTogether = ControlWindowPrimitives.CreateCheckBox(
        "Align Start/End Together",
        "Synchronize start and end outer edge mode, skew angle, and scale controls");
    private readonly DropDown _startOuterEdge = ControlWindowPrimitives.CreateCompactDropDown("Edge Align", "Skew");
    private readonly DropDown _endOuterEdge = ControlWindowPrimitives.CreateCompactDropDown("Edge Align", "Skew");
    private readonly NumericStepper _startSkewDeg = ControlWindowPrimitives.CreateStepper(-75.0, 75.0, 1.0, 1, 56, "Start Skew Angle (deg)");
    private readonly NumericStepper _endSkewDeg = ControlWindowPrimitives.CreateStepper(-75.0, 75.0, 1.0, 1, 56, "End Skew Angle (deg)");

    // 5. CV Adjustment (Scale / True Length)
    private readonly Panel _scalePanel = new();
    private readonly Label _startTanLabel = ControlWindowPrimitives.MakeLeftLabel("Start Tan", 58);
    private readonly Label _endTanLabel = ControlWindowPrimitives.MakeLeftLabel("End Tan", 58);
    private readonly Slider _startTanSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _startTanNum = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 66, "Starting Tangent Length (or Scale when Tangent Balance is ON)");
    private readonly Slider _endTanSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _endTanNum = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 66, "Ending Tangent Length");

    private readonly Panel _g2ScalePanel = new();
    private readonly CheckBox _autoScaleG2 = ControlWindowPrimitives.CreateCheckBox(
        "AutoScale G2",
        "Proportionally scale G2 curvature row when adjusting tangent scale");
    private readonly Label _startCurvLabel = ControlWindowPrimitives.MakeLeftLabel("Start G2", 58);
    private readonly Label _endCurvLabel = ControlWindowPrimitives.MakeLeftLabel("End G2", 58);
    private readonly Slider _startCurvSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _startCurvNum = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 66, "Starting G2 Length (or Scale when Tangent Balance is ON)");
    private readonly Slider _endCurvSlider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _endCurvNum = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 66, "Ending G2 Length");

    private readonly Panel _g3ScalePanel = new();
    private readonly CheckBox _autoScaleG3 = ControlWindowPrimitives.CreateCheckBox(
        "AutoScale G3",
        "Proportionally scale G3 row when adjusting tangent or curvature scale (mutually exclusive with AutoScale G2)");
    private readonly Label _startG3Label = ControlWindowPrimitives.MakeLeftLabel("Start G3", 58);
    private readonly Label _endG3Label = ControlWindowPrimitives.MakeLeftLabel("End G3", 58);
    private readonly Slider _startG3Slider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _startG3Num = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 66, "Starting G3 Length (or Scale when Tangent Balance is ON)");
    private readonly Slider _endG3Slider = ControlWindowPrimitives.CreateSmoothSlider(ScaleSliderMinInt, ScaleSliderMaxInt, 250);
    private readonly NumericStepper _endG3Num = ControlWindowPrimitives.CreateStepper(-100000.0, 100000.0, 0.1, 3, 66, "Ending G3 Length");

    private ScaleRowBinding _startTanRow = null!;
    private ScaleRowBinding _endTanRow = null!;
    private ScaleRowBinding _startCurvRow = null!;
    private ScaleRowBinding _endCurvRow = null!;
    private ScaleRowBinding _startG3Row = null!;
    private ScaleRowBinding _endG3Row = null!;

    // 5b. Custom CV Manual Editing
    private readonly CheckBox _customCvCheck = ControlWindowPrimitives.CreateCheckBox(
        "Custom CV",
        "Enable direct manual CV editing with local 3-axis gizmo (hides G1/G2/G3 scale arrows while active)");
    private readonly Panel _customCvPanel = new();
    private readonly CheckBox _customFree3DCheck = ControlWindowPrimitives.CreateCheckBox(
        "Free 3D CV",
        "Unlock normal-direction (Blue) CV dragging on interior rows (may affect G2/G3 continuity)");
    private readonly Label _customEditedCountLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        TextAlignment = TextAlignment.Right,
        VerticalAlignment = VerticalAlignment.Center
    };
    private readonly Button _customSmoothBtn = ControlWindowPrimitives.CreateButton(
        "Smooth CVs",
        74,
        "Apply gentle Laplacian smoothing to edited custom CVs");
    private readonly Button _customResetBtn = ControlWindowPrimitives.CreateButton(
        "Reset CVs",
        68,
        "Clear all custom manual CV offsets");

    // 6. Partials & Orientation
    private readonly Panel _partialsPanel = new();
    private readonly Slider _partialStartSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 990, 100);
    private readonly NumericStepper _partialStartNum = ControlWindowPrimitives.CreateStepper(0.000, 0.990, 0.01, 3, 60, "Master Partial Start [0, 1]");
    private readonly Slider _partialEndSlider = ControlWindowPrimitives.CreateSmoothSlider(10, 1000, 100);
    private readonly NumericStepper _partialEndNum = ControlWindowPrimitives.CreateStepper(0.010, 1.000, 0.01, 3, 60, "Master Partial End [0, 1]");
    private readonly CheckBox _flipMasterDir = ControlWindowPrimitives.CreateCheckBox(
        "Flip Master Dir",
        "Reverse alignment direction along the master boundary");
    private readonly CheckBox _flipMasterNormal = ControlWindowPrimitives.CreateCheckBox(
        "Flip Ref Normal",
        "Flip the master surface normal / cross-tangent reference orientation");

    // --- Tab 2: Options ---
    private readonly DropDown _continuityCheck = ControlWindowPrimitives.CreateCompactDropDown(
        "Tool Defined", "G0 Position", "G1 Tangent", "G2 Curvature", "G3 Curvature");
    private readonly CheckBox _showDeviationComb = ControlWindowPrimitives.CreateCheckBox(
        "Show Deviation Comb",
        "Draw real-time G0/G1/G2/G3 boundary deviation comb in the viewport");
    private readonly Slider _combScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _combScaleNum = ControlWindowPrimitives.CreateStepper(
        0.0, 10.0, 0.5, 1, 54,
        "0.0 = Auto-scale; >0 = manual deviation comb scale multiplier");
    private readonly DropDown _g2Metric = ControlWindowPrimitives.CreateCompactDropDown("Alias (0-1)", "Percent (%)");
    private readonly CheckBox _proxyDisplayCheck = ControlWindowPrimitives.CreateCheckBox(
        "Enable Proxy Display",
        "Overlay the original unaligned surface control hull in translucent green");
    private readonly CheckBox _showCvHullCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show CV Hull",
        "Display the aligned surface control polygon and CVs");

    private readonly DropDown _dragUpdate = ControlWindowPrimitives.CreateCompactDropDown(
        "Live", "Wireframe on Drag", "On Release");
    private readonly Slider _dragSensSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _dragSensNum = ControlWindowPrimitives.CreateStepper(
        0, 100, 1, 0, 52,
        "0 = default 1:1 drag speed; higher = finer / slower control (Ctrl = 0.15x)");
    private readonly DropDown _modifyMode = ControlWindowPrimitives.CreateCompactDropDown("In-Place", "Keep Original");
    private readonly CheckBox _createHistoryCheck = ControlWindowPrimitives.CreateCheckBox(
        "Create History",
        "Automatically update the aligned surface when the master geometry changes");
    private readonly CheckBox _makeNonRationalCheck = ControlWindowPrimitives.CreateCheckBox(
        "Make Non-Rational",
        "Convert weighted rational NURBS input into unweighted Class-A non-rational surface");

    // --- Pinned Footer ---
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _cvStatusLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = Color.FromArgb(40, 145, 225),
        TextAlignment = TextAlignment.Left,
        Wrap = WrapMode.Word,
        Visible = false
    };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo Align parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo Align parameter change (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Defaults", 56, "Reset Align parameters and display options to factory defaults");
    private readonly Button _revertBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel and close without modifying original surface (Esc)");
    private readonly Button _applyBtn = ControlWindowPrimitives.CreateButton("Apply", 58, "Commit aligned surface (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<AlignDefinition>? ParametersChanged;
    public event Action<AlignDefinition>? SliderDragging;
    public event Action? SliderDragCompleted;
    public event Action? RefreshViewVectorRequested;
    public event Action? PickVectorRequested;
    public event Action? UseCosRequested;
    public event Action? SmoothCvsRequested;
    public event Action? ResetCvsRequested;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? RevertRequested;
    public event Action? ApplyRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformAlignDialog(AlignDefinition initialDefinition, bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        _masterHasSurface = _preSelectionMode || _definition.HasMasterSurface;
        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);
        _vectorPanel = new VectorOptionsPanel(includeNormalOption: true, labelWidth: 64, extraActionButton: _useCosBtn);

        _allDropDowns = new[]
        {
            _continuity, _alignmentType, _oppositeEdgeLock,
            _startOuterEdge, _endOuterEdge,
            _continuityCheck, _g2Metric, _dragUpdate, _modifyMode
        }.Concat(_vectorPanel.TrackedDropDowns).ToArray();
        _allSteppers =
        [
            _posInfluenceNum, _extraCvRows, _blendFactorNum,
            _uDegree, _uSpans, _vDegree, _vSpans, _fairingNum,
            _startSkewDeg, _endSkewDeg,
            _startTanNum, _endTanNum, _startCurvNum, _endCurvNum, _startG3Num, _endG3Num,
            _partialStartNum, _partialEndNum, _combScaleNum, _dragSensNum
        ];
        _allSpaceControls = new Control[]
        {
            _lockPositionRow, _flipTangentCheck, _vectorConstraintCheck, _shrinkToFitCheck, _extendCosCheck, _noCosCheck,
            _tangentBalance, _blendingCheck, _partialCheck, _explicitControlCheck, _optimizeCvLayoutCheck,
            _alignStartEndTogether, _autoScaleG2, _autoScaleG3, _customCvCheck, _customFree3DCheck,
            _flipMasterDir, _flipMasterNormal,
            _showDeviationComb, _proxyDisplayCheck, _showCvHullCheck, _createHistoryCheck, _makeNonRationalCheck
        }.Concat(_vectorPanel.TrackedSpaceConsumingControls).ToArray();
        _allButtons = new[]
        {
            _customSmoothBtn, _customResetBtn, _undoBtn, _redoBtn, _resetBtn, _revertBtn, _applyBtn
        }.Concat(_vectorPanel.TrackedButtons).ToArray();

        Title = isEditMode ? "Freeform Align (Edit)" : "Freeform Align Control";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;
        _applyBtn.Text = isEditMode ? "Update" : "Apply";
        _modifyMode.Enabled = !isEditMode;

        BuildLayout();
        WireEvents();
        SyncFromDefinition(_definition);
        ApplyAdaptiveSizeAndLocation("Align", BaseClientWidth, BaseClientHeight);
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
                _cvStatusLabel,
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
        _vectorConstraintPanel.Content = _vectorConstraintCheck;
        _projectOptionsPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                ControlWindowPrimitives.MakeCheckPairRow(_shrinkToFitCheck, _extendCosCheck),
                _noCosCheck
            }
        };
        _vectorHostPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items = { _vectorPanel }
        };
        _posInfluencePanel.Content = ControlWindowPrimitives.MakeSliderRow("Pos. Infl.", _posInfluenceSlider, _posInfluenceNum, 56);

        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Align Options"));
        stack.Items.Add(new TableLayout
        {
            Spacing = new Size(6, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Continuity", 68), false),
                    new TableCell(_continuity, true),
                    new TableCell(_flipTangentCheck, false))
            }
        });
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_lockPositionRow, _tangentBalance));
        stack.Items.Add(new TableLayout
        {
            Spacing = new Size(6, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Align Type", 68), false),
                    new TableCell(_alignmentType, true),
                    new TableCell(_vectorConstraintPanel, false))
            }
        });
        stack.Items.Add(_projectOptionsPanel);
        stack.Items.Add(_vectorHostPanel);
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_blendingCheck, _partialCheck));
        stack.Items.Add(_explicitControlCheck);
        stack.Items.Add(_posInfluencePanel);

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
                ControlWindowPrimitives.MakeLabeledRow("Extra Rows", _extraCvRows, 68, stretchControl: false),
                ControlWindowPrimitives.MakeSliderRow("Blend Fact.", _blendFactorSlider, _blendFactorNum, 60),
                ControlWindowPrimitives.MakeLabeledRow("Opp. Lock", _oppositeEdgeLock, 68)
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
                },
                new TableLayout
                {
                    Spacing = new Size(6, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("Fairing", 56), false),
                            new TableCell(_fairingNum, false),
                            new TableCell(null, true),
                            new TableCell(_optimizeCvLayoutCheck, false))
                    }
                }
            }
        };
        stack.Items.Add(_explicitPanel);

        // 4. Outer Edge
        _outerEdgePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Outer Edge"),
                _alignStartEndTogether,
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("Start", 34), false),
                            new TableCell(_startOuterEdge, true),
                            new TableCell(_startSkewDeg, false))
                    }
                },
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("End", 34), false),
                            new TableCell(_endOuterEdge, true),
                            new TableCell(_endSkewDeg, false))
                    }
                }
            }
        };
        stack.Items.Add(_outerEdgePanel);

        // 5. CV Adjustment (Scale / True Length)
        Control startTanRowCtrl = MakeScaleSliderRow(_startTanLabel, _startTanSlider, _startTanNum);
        Control endTanRowCtrl = MakeScaleSliderRow(_endTanLabel, _endTanSlider, _endTanNum);
        Control startCurvRowCtrl = MakeScaleSliderRow(_startCurvLabel, _startCurvSlider, _startCurvNum);
        Control endCurvRowCtrl = MakeScaleSliderRow(_endCurvLabel, _endCurvSlider, _endCurvNum);
        Control startG3RowCtrl = MakeScaleSliderRow(_startG3Label, _startG3Slider, _startG3Num);
        Control endG3RowCtrl = MakeScaleSliderRow(_endG3Label, _endG3Slider, _endG3Num);

        _startTanRow = new ScaleRowBinding
        {
            Label = _startTanLabel, RowContainer = startTanRowCtrl, Slider = _startTanSlider, Stepper = _startTanNum,
            TrueLengthLabel = "Start Tan", RatioLabel = "Tan Scale"
        };
        _endTanRow = new ScaleRowBinding
        {
            Label = _endTanLabel, RowContainer = endTanRowCtrl, Slider = _endTanSlider, Stepper = _endTanNum,
            TrueLengthLabel = "End Tan", RatioLabel = "End Tan"
        };
        _startCurvRow = new ScaleRowBinding
        {
            Label = _startCurvLabel, RowContainer = startCurvRowCtrl, Slider = _startCurvSlider, Stepper = _startCurvNum,
            TrueLengthLabel = "Start G2", RatioLabel = "G2 Scale"
        };
        _endCurvRow = new ScaleRowBinding
        {
            Label = _endCurvLabel, RowContainer = endCurvRowCtrl, Slider = _endCurvSlider, Stepper = _endCurvNum,
            TrueLengthLabel = "End G2", RatioLabel = "End G2"
        };
        _startG3Row = new ScaleRowBinding
        {
            Label = _startG3Label, RowContainer = startG3RowCtrl, Slider = _startG3Slider, Stepper = _startG3Num,
            TrueLengthLabel = "Start G3", RatioLabel = "G3 Scale"
        };
        _endG3Row = new ScaleRowBinding
        {
            Label = _endG3Label, RowContainer = endG3RowCtrl, Slider = _endG3Slider, Stepper = _endG3Num,
            TrueLengthLabel = "End G3", RatioLabel = "End G3"
        };

        _g2ScalePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                _autoScaleG2,
                startCurvRowCtrl,
                endCurvRowCtrl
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
                startG3RowCtrl,
                endG3RowCtrl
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
                startTanRowCtrl,
                endTanRowCtrl,
                _g2ScalePanel,
                _g3ScalePanel
            }
        };
        stack.Items.Add(_scalePanel);

        // 5b. Custom CV Manual Editing (available at G0-G3)
        _customCvPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(14, 1, 0, 2),
            Items =
            {
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(_customFree3DCheck, false),
                            new TableCell(_customEditedCountLabel, true))
                    }
                },
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(_customSmoothBtn, false),
                            new TableCell(_customResetBtn, false),
                            new TableCell(null, true))
                    }
                }
            }
        };
        stack.Items.Add(_customCvCheck);
        stack.Items.Add(_customCvPanel);

        // 6. Partials
        _partialsPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Partials"),
                ControlWindowPrimitives.MakeSliderRow("Start", _partialStartSlider, _partialStartNum, 42),
                ControlWindowPrimitives.MakeSliderRow("End", _partialEndSlider, _partialEndNum, 42)
            }
        };
        stack.Items.Add(_partialsPanel);

        // Orientation quick toggles
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_flipMasterDir, _flipMasterNormal));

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
                ControlWindowPrimitives.MakeLabeledRow("Check Type", _continuityCheck, 70),
                _showDeviationComb,
                ControlWindowPrimitives.MakeSliderRow("Comb Scale", _combScaleSlider, _combScaleNum, 70),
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
        _alignmentType.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            RefreshScaleRows(ratioMode: IsEffectiveTangentBalance());
            UpdateConditionalVisibility();
            _suppressEvents = false;
            EmitChanged();
        };
        _vectorConstraintCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            RefreshScaleRows(ratioMode: IsEffectiveTangentBalance());
            UpdateConditionalVisibility();
            _suppressEvents = false;
            EmitChanged();
        };
        _shrinkToFitCheck.CheckedChanged += (_, _) => EmitChanged();
        _extendCosCheck.CheckedChanged += (_, _) => EmitChanged();
        _noCosCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _useCosBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); UseCosRequested?.Invoke(); };
        _vectorPanel.SpecChanged += _ => EmitChanged();
        _vectorPanel.RefreshViewRequested += () => RefreshViewVectorRequested?.Invoke();
        _vectorPanel.PickVectorRequested += () => PickVectorRequested?.Invoke();
        _lockPositionRow.CheckedChanged += (_, _) => EmitChanged();
        _tangentBalance.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            bool tanBal = _tangentBalance.Checked == true;
            if (tanBal)
                SyncEndScalesToStartCore();
            RefreshScaleRows(ratioMode: tanBal);
            UpdateConditionalVisibility();
            _suppressEvents = false;
            EmitChanged();
        };
        _blendingCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _partialCheck.CheckedChanged += (_, _) =>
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

        BindSliderAndStepper(_posInfluenceSlider, _posInfluenceNum, 100.0, null);
        _extraCvRows.ValueChanged += (_, _) => EmitChanged();
        BindSliderAndStepper(_blendFactorSlider, _blendFactorNum, 100.0, null);
        _oppositeEdgeLock.SelectedIndexChanged += (_, _) => EmitChanged();

        _uDegree.ValueChanged += (_, _) => EmitChanged();
        _uSpans.ValueChanged += (_, _) => EmitChanged();
        _vDegree.ValueChanged += (_, _) => EmitChanged();
        _vSpans.ValueChanged += (_, _) => EmitChanged();
        _fairingNum.ValueChanged += (_, _) => EmitChanged();
        _optimizeCvLayoutCheck.CheckedChanged += (_, _) => EmitChanged();

        _alignStartEndTogether.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_alignStartEndTogether.Checked == true)
            {
                _suppressEvents = true;
                _endOuterEdge.SelectedIndex = _startOuterEdge.SelectedIndex;
                _endSkewDeg.Value = _startSkewDeg.Value;
                SyncEndScalesToStartCore();
                RefreshScaleRows(ratioMode: _tangentBalance.Checked == true);
                _suppressEvents = false;
            }
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _startOuterEdge.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_alignStartEndTogether.Checked == true)
            {
                _suppressEvents = true;
                _endOuterEdge.SelectedIndex = _startOuterEdge.SelectedIndex;
                _suppressEvents = false;
            }
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _endOuterEdge.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _startSkewDeg.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_alignStartEndTogether.Checked == true)
            {
                _suppressEvents = true;
                _endSkewDeg.Value = _startSkewDeg.Value;
                _suppressEvents = false;
            }
            EmitChanged();
        };
        _endSkewDeg.ValueChanged += (_, _) => EmitChanged();

        bool ScalesLinked() => _alignStartEndTogether.Checked == true || _tangentBalance.Checked == true;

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

        _customCvCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_customCvCheck.Checked == true && _showCvHullCheck.Checked != true)
            {
                _suppressEvents = true;
                _showCvHullCheck.Checked = true;
                _suppressEvents = false;
            }
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _customFree3DCheck.CheckedChanged += (_, _) => EmitChanged();
        _customSmoothBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); SmoothCvsRequested?.Invoke(); };
        _customResetBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); ResetCvsRequested?.Invoke(); };

        BindSliderAndStepper(_partialStartSlider, _partialStartNum, 1000.0, () =>
        {
            if (_partialStartNum.Value > _partialEndNum.Value - 0.01)
            {
                _partialEndNum.Value = System.Math.Min(1.0, _partialStartNum.Value + 0.01);
                _partialEndSlider.Value = (int)System.Math.Round(_partialEndNum.Value * 1000.0);
            }
        });
        BindSliderAndStepper(_partialEndSlider, _partialEndNum, 1000.0, () =>
        {
            if (_partialEndNum.Value < _partialStartNum.Value + 0.01)
            {
                _partialStartNum.Value = System.Math.Max(0.0, _partialEndNum.Value - 0.01);
                _partialStartSlider.Value = (int)System.Math.Round(_partialStartNum.Value * 1000.0);
            }
        });

        _flipTangentCheck.CheckedChanged += (_, _) => EmitChanged();
        _flipMasterDir.CheckedChanged += (_, _) => EmitChanged();
        _flipMasterNormal.CheckedChanged += (_, _) => EmitChanged();

        // Tab 2 options
        _continuityCheck.SelectedIndexChanged += (_, _) => EmitChanged();
        _showDeviationComb.CheckedChanged += (_, _) => EmitChanged();
        BindSliderAndStepper(_combScaleSlider, _combScaleNum, 10.0, null);
        _g2Metric.SelectedIndexChanged += (_, _) => EmitChanged();
        _proxyDisplayCheck.CheckedChanged += (_, _) => EmitChanged();
        _showCvHullCheck.CheckedChanged += (_, _) => EmitChanged();
        _dragUpdate.SelectedIndexChanged += (_, _) => EmitChanged();
        BindSliderAndStepper(_dragSensSlider, _dragSensNum, 1.0, null);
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

    private void SyncEndScalesToStartCore()
    {
        _endTanRow.StoredScale = _startTanRow.StoredScale;
        _endCurvRow.StoredScale = _startCurvRow.StoredScale;
        _endG3Row.StoredScale = _startG3Row.StoredScale;
    }

    private void BindScaleRow(ScaleRowBinding row, ScaleRowBinding peer, Func<bool> isLinked)
    {
        row.Slider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _isDraggingScaleSlider = true;
            _suppressEvents = true;
            double displayVal = SliderIntToDisplayValue(row.Slider.Value, row.SliderMinVal, row.SliderMaxVal);
            double nextScale = row.IsRatioMode ? displayVal : (displayVal / row.CurrentBaseArm);
            row.StoredScale = System.Math.Clamp(nextScale, -50.0, 50.0);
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
            double nextScale = row.IsRatioMode ? displayVal : (displayVal / row.CurrentBaseArm);
            row.StoredScale = System.Math.Clamp(nextScale, -50.0, 50.0);
            // Clamp ONLY the slider thumb visually; never overwrite the exact stepper value or StoredScale.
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

    private void RefreshScaleRows(bool ratioMode)
    {
        ConfigureScaleRow(_startTanRow, _baseArmLengths.StartArm01, ratioMode);
        ConfigureScaleRow(_endTanRow, _baseArmLengths.EndArm01, ratioMode);
        ConfigureScaleRow(_startCurvRow, _baseArmLengths.StartArm12, ratioMode);
        ConfigureScaleRow(_endCurvRow, _baseArmLengths.EndArm12, ratioMode);
        ConfigureScaleRow(_startG3Row, _baseArmLengths.StartArm23, ratioMode);
        ConfigureScaleRow(_endG3Row, _baseArmLengths.EndArm23, ratioMode);
    }

    private static void ConfigureScaleRow(ScaleRowBinding row, double baseArm, bool ratioMode)
    {
        double arm = System.Math.Max(baseArm, 1e-4);
        row.CurrentBaseArm = arm;
        row.IsRatioMode = ratioMode;
        row.Label.Text = ratioMode ? row.RatioLabel : row.TrueLengthLabel;

        if (ratioMode)
        {
            row.SliderMinVal = -4.0;
            row.SliderMaxVal = 4.0;
            if (row.Stepper.DecimalPlaces != 2) row.Stepper.DecimalPlaces = 2;
            row.Stepper.MinValue = -50.0;
            row.Stepper.MaxValue = 50.0;
            row.Stepper.Increment = 0.05;
        }
        else
        {
            row.SliderMinVal = -2.5 * arm;
            row.SliderMaxVal = 3.5 * arm;
            if (row.Stepper.DecimalPlaces != 3) row.Stepper.DecimalPlaces = 3;
            row.Stepper.MinValue = -100000.0;
            row.Stepper.MaxValue = 100000.0;
            row.Stepper.Increment = System.Math.Max(System.Math.Round(arm * 0.05, 3), 0.001);
        }

        ApplyScaleRowVisuals(row);
    }

    private static void ApplyScaleRowVisuals(ScaleRowBinding row)
    {
        double displayVal = row.IsRatioMode ? row.StoredScale : (row.StoredScale * row.CurrentBaseArm);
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

    private static bool IsValidBaseArms(AlignBaseArmLengths a) =>
        a.StartArm01 > 0.0 && a.EndArm01 > 0.0 && double.IsFinite(a.StartArm01) && double.IsFinite(a.EndArm01);

    private static bool AreBaseArmsClose(AlignBaseArmLengths a, AlignBaseArmLengths b)
    {
        const double eps = 1e-5;
        return System.Math.Abs(a.StartArm01 - b.StartArm01) <= eps
            && System.Math.Abs(a.EndArm01 - b.EndArm01) <= eps
            && System.Math.Abs(a.StartArm12 - b.StartArm12) <= eps
            && System.Math.Abs(a.EndArm12 - b.EndArm12) <= eps
            && System.Math.Abs(a.StartArm23 - b.StartArm23) <= eps
            && System.Math.Abs(a.EndArm23 - b.EndArm23) <= eps;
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

        slider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();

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
        _sliderSettleGuard.NotifyDragTick();
        SliderDragging?.Invoke(_definition.Clone());
    }

    private void CompleteSliderDrag()
    {
        _isDraggingScaleSlider = false;
        SyncDefinitionFromControls();
        SliderDragCompleted?.Invoke();
    }

    public void SyncFromDefinition(
        AlignDefinition def,
        AlignBaseArmLengths? baseArmLengths = null,
        Vector3d? resolvedVectorDir = null)
    {
        _isDraggingScaleSlider = false;
        _suppressEvents = true;
        _definition = def.Clone();
        _masterHasSurface = _preSelectionMode || _definition.HasMasterSurface;
        if (baseArmLengths.HasValue && IsValidBaseArms(baseArmLengths.Value))
        {
            _baseArmLengths = baseArmLengths.Value;
            _hasBaseArmLengths = true;
        }
        var p = _definition.Parameters;

        _continuity.SelectedIndex = _masterHasSurface ? (int)p.Continuity : 0;
        _continuity.Enabled = _masterHasSurface;
        bool isProjectedOnly = _definition.MasterSegments.Count > 0 &&
            _definition.MasterSegments[0].Kind == AlignMasterKind.ProjectedSurface;
        _alignmentType.SelectedIndex = isProjectedOnly
            ? (int)SurfaceAlignmentType.Project
            : (_masterHasSurface ? (int)p.AlignmentType : (int)SurfaceAlignmentType.Edge);
        _alignmentType.Enabled = _masterHasSurface && !isProjectedOnly;
        _vectorConstraintCheck.Checked = p.VectorConstraint;
        _shrinkToFitCheck.Checked = p.ShrinkToFit;
        _extendCosCheck.Checked = p.ExtendCos;
        _noCosCheck.Checked = p.NoCos;
        _vectorPanel.SetSpec(p.VectorSpec, resolvedVectorDir);
        _lockPositionRow.Checked = p.LockPositionRow;
        _tangentBalance.Checked = p.TangentBalance;
        _blendingCheck.Checked = p.Blending;
        _partialCheck.Checked = p.Partial;
        _explicitControlCheck.Checked = p.ExplicitControl;

        SetSliderAndStepper(_posInfluenceSlider, _posInfluenceNum, p.PositionInfluence, 100.0);

        _extraCvRows.Value = System.Math.Clamp(p.ExtraCvRows, 0, 16);
        SetSliderAndStepper(_blendFactorSlider, _blendFactorNum, p.BlendFactor, 100.0);
        _oppositeEdgeLock.SelectedIndex = System.Math.Clamp(p.OppositeEdgeLock + 1, 0, 4);

        int baseUDeg = _definition.BaseSurfaceSnapshot?.UDegree ?? 3;
        int baseVDeg = _definition.BaseSurfaceSnapshot?.VDegree ?? 3;
        int baseUSpans = _definition.BaseSurfaceSnapshot?.USpans ?? 1;
        int baseVSpans = _definition.BaseSurfaceSnapshot?.VSpans ?? 1;

        _uDegree.Value = System.Math.Clamp(p.ExplicitUDegree ?? baseUDeg, 1, 11);
        _uSpans.Value = System.Math.Clamp(p.ExplicitUSpans ?? baseUSpans, 1, 32);
        _vDegree.Value = System.Math.Clamp(p.ExplicitVDegree ?? baseVDeg, 1, 11);
        _vSpans.Value = System.Math.Clamp(p.ExplicitVSpans ?? baseVSpans, 1, 32);
        _fairingNum.Value = System.Math.Clamp(p.FairingWeight, 0.0, 0.05);
        _optimizeCvLayoutCheck.Checked = p.OptimizeCvLayout;

        _alignStartEndTogether.Checked = p.AlignStartEndTogether;
        _startOuterEdge.SelectedIndex = (int)p.StartOuterEdge;
        _endOuterEdge.SelectedIndex = (int)p.EffectiveEndOuterEdge;
        _startSkewDeg.Value = System.Math.Clamp(p.StartSkewAngleDeg, -75.0, 75.0);
        _endSkewDeg.Value = System.Math.Clamp(p.EffectiveEndSkewAngleDeg, -75.0, 75.0);

        _startTanRow.StoredScale = System.Math.Clamp(p.StartTangentScale, -50.0, 50.0);
        _endTanRow.StoredScale = System.Math.Clamp(p.EffectiveEndTangentScale, -50.0, 50.0);

        _autoScaleG2.Checked = p.EffectiveAutoScaleG2;
        _startCurvRow.StoredScale = System.Math.Clamp(p.StartCurvatureScale, -50.0, 50.0);
        _endCurvRow.StoredScale = System.Math.Clamp(p.EffectiveEndCurvatureScale, -50.0, 50.0);

        _autoScaleG3.Checked = p.EffectiveAutoScaleG3;
        _startG3Row.StoredScale = System.Math.Clamp(p.StartG3Scale, -50.0, 50.0);
        _endG3Row.StoredScale = System.Math.Clamp(p.EffectiveEndG3Scale, -50.0, 50.0);

        RefreshScaleRows(ratioMode: p.TangentBalance && p.AlignmentType == SurfaceAlignmentType.Edge && !p.VectorConstraint);

        _customCvCheck.Checked = p.CustomCvEnabled;
        _customFree3DCheck.Checked = p.CustomFree3DCvDrag;
        int editedCvCount = p.CustomCvOffsets?.Count ?? 0;
        _customEditedCountLabel.Text = editedCvCount > 0 ? $"{editedCvCount} edited" : string.Empty;
        _customSmoothBtn.Enabled = !_preSelectionMode && editedCvCount > 0;
        _customResetBtn.Enabled = !_preSelectionMode && editedCvCount > 0;

        SetSliderAndStepper(_partialStartSlider, _partialStartNum, p.PartialStart, 1000.0);
        SetSliderAndStepper(_partialEndSlider, _partialEndNum, p.PartialEnd, 1000.0);
        _flipMasterDir.Checked = p.FlipMasterDirection;
        _flipMasterNormal.Checked = p.FlipMasterNormal;
        _flipTangentCheck.Checked = p.FlipTangent;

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

    public void UpdateVectorReadout(Vector3d? resolvedVectorDir)
    {
        _vectorPanel.UpdateResolvedReadout(resolvedVectorDir);
    }

    public void UpdateCvStatus(string text)
    {
        string value = text ?? string.Empty;
        _cvStatusLabel.Text = value;
        _cvStatusLabel.Visible = !string.IsNullOrEmpty(value);
    }

    private void UpdateConditionalVisibility()
    {
        var cont = _masterHasSurface
            ? (ContinuityOrder)System.Math.Clamp(_continuity.SelectedIndex, 0, 3)
            : ContinuityOrder.G0;

        bool g1Plus = cont >= ContinuityOrder.G1;
        bool g2Plus = cont >= ContinuityOrder.G2;
        bool g3Plus = cont >= ContinuityOrder.G3;
        bool isProject = _masterHasSurface && _alignmentType.SelectedIndex == (int)SurfaceAlignmentType.Project;
        bool isEdgeVector = _masterHasSurface && !isProject && _vectorConstraintCheck.Checked == true && g1Plus;
        bool together = _alignStartEndTogether.Checked == true;
        bool tanBal = _tangentBalance.Checked == true && !isProject && !isEdgeVector;

        _lockPositionRow.Enabled = g1Plus;
        _tangentBalance.Visible = !isProject && !isEdgeVector;
        _tangentBalance.Enabled = g1Plus && !isProject && !isEdgeVector;

        _vectorConstraintPanel.Visible = !isProject;
        _vectorConstraintCheck.Enabled = !isProject && g1Plus && _masterHasSurface;
        _projectOptionsPanel.Visible = isProject;
        _extendCosCheck.Enabled = isProject && _noCosCheck.Checked != true;
        _useCosBtn.Visible = isProject;
        _vectorHostPanel.Visible = _masterHasSurface && (isProject || isEdgeVector);
        _posInfluencePanel.Visible = !isProject && !isEdgeVector;

        _blendingPanel.Visible = _blendingCheck.Checked == true;
        _explicitPanel.Visible = _explicitControlCheck.Checked == true;
        _outerEdgePanel.Visible = g1Plus && !isProject && !isEdgeVector;
        _scalePanel.Visible = g1Plus;
        _g2ScalePanel.Visible = g2Plus;
        _g3ScalePanel.Visible = g3Plus;
        _customCvPanel.Visible = _customCvCheck.Checked == true;
        _partialsPanel.Visible = _partialCheck.Checked == true;

        _endOuterEdge.Enabled = !together;
        _startSkewDeg.Enabled = _startOuterEdge.SelectedIndex == (int)AlignOuterEdgeMode.Skew;
        _endSkewDeg.Enabled = !together && _endOuterEdge.SelectedIndex == (int)AlignOuterEdgeMode.Skew;

        bool showEndScaleRows = !tanBal;
        _endTanRow.RowContainer.Visible = showEndScaleRows;
        _endCurvRow.RowContainer.Visible = showEndScaleRows;
        _endG3Row.RowContainer.Visible = showEndScaleRows;

        bool endScaleEnabled = !together && !tanBal;
        _endTanSlider.Enabled = endScaleEnabled;
        _endTanNum.Enabled = endScaleEnabled;
        _endCurvSlider.Enabled = endScaleEnabled;
        _endCurvNum.Enabled = endScaleEnabled;
        _endG3Slider.Enabled = endScaleEnabled;
        _endG3Num.Enabled = endScaleEnabled;

        _flipMasterNormal.Enabled = _masterHasSurface;
        _flipTangentCheck.Enabled = _masterHasSurface && g1Plus;
    }

    public void UpdateUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    public void UpdateDiagnostics(
        AlignSolveResult? result,
        string? error,
        double modelAbsoluteTolerance,
        bool masterHasSurface)
    {
        _masterHasSurface = masterHasSurface;
        if (result is null || !result.Success || result.Surface is null || result.Diagnostics is null)
        {
            _statusLabel.Text = "Align solve failed";
            _diagnosticsLabel.Text = error ?? result?.ErrorMessage ?? "Unable to solve surface alignment.";
            return;
        }

        if (IsValidBaseArms(result.BaseArmLengths))
        {
            bool armsChanged = !_hasBaseArmLengths || !AreBaseArmsClose(_baseArmLengths, result.BaseArmLengths);
            _baseArmLengths = result.BaseArmLengths;
            _hasBaseArmLengths = true;
            if (armsChanged && !_isDraggingScaleSlider)
            {
                bool prevSuppress = _suppressEvents;
                _suppressEvents = true;
                RefreshScaleRows(ratioMode: IsEffectiveTangentBalance());
                _suppressEvents = prevSuppress;
            }
        }

        var srf = result.Surface;
        string regimeTag = result.UsedExactRegimeA ? "[Exact]" : "[Explicit]";
        string ratTag = srf.IsRational ? " · Rational" : "";
        _statusLabel.Text =
            $"{regimeTag} U: Deg {srf.UDegree}/{srf.USpans}sp · V: Deg {srf.VDegree}/{srf.VSpans}sp ({srf.UCount}×{srf.VCount} CVs){ratTag}";

        var m = result.Diagnostics.Metrics;
        var cont = masterHasSurface ? _definition.Parameters.Continuity : ContinuityOrder.G0;
        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);

        bool g0Ok = m.MaxPositionError <= g0Tol;
        bool g1Ok = !masterHasSurface || cont < ContinuityOrder.G1 || m.MaxTangentAngleDeg <= 0.1;
        bool g2Ok = !masterHasSurface || cont < ContinuityOrder.G2
            || m.MaxCurvatureAbsoluteError <= 1e-3
            || (_definition.G2Metric == G2MetricMode.AliasNormalized
                ? m.MaxCurvatureAliasError <= 0.05
                : m.MaxCurvatureRelativeError <= 0.02);
        bool g3Ok = !masterHasSurface || cont < ContinuityOrder.G3 || m.MaxCurvatureRateError <= 0.02;

        static string Mark(bool ok) => ok ? "✓" : "✗";
        string g2Text = _definition.G2Metric == G2MetricMode.AliasNormalized
            ? $"{m.MaxCurvatureAliasError:F3}"
            : $"{m.MaxCurvatureRelativeError * 100.0:F1}%";

        string diagLine;
        if (!masterHasSurface || cont == ContinuityOrder.G0)
        {
            diagLine = $"G0: {m.MaxPositionError:F4} {Mark(g0Ok)}";
        }
        else if (cont == ContinuityOrder.G1)
        {
            diagLine = $"G0: {m.MaxPositionError:F4} {Mark(g0Ok)} | G1: {m.MaxTangentAngleDeg:F3}° {Mark(g1Ok)}";
        }
        else if (cont == ContinuityOrder.G2)
        {
            diagLine = $"G0: {m.MaxPositionError:F4} {Mark(g0Ok)} | G1: {m.MaxTangentAngleDeg:F3}° {Mark(g1Ok)} | G2: {g2Text} {Mark(g2Ok)}";
        }
        else
        {
            diagLine = $"G0 {m.MaxPositionError:F4}{Mark(g0Ok)} | G1 {m.MaxTangentAngleDeg:F3}°{Mark(g1Ok)} | G2 {g2Text}{Mark(g2Ok)} | G3 {m.MaxCurvatureRateError:F3}{Mark(g3Ok)}";
        }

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
        var cont = _masterHasSurface
            ? (ContinuityOrder)System.Math.Clamp(_continuity.SelectedIndex, 0, 3)
            : ContinuityOrder.G0;

        bool explicitOn = _explicitControlCheck.Checked == true;
        bool together = _alignStartEndTogether.Checked == true;
        var alignType = _masterHasSurface
            ? (SurfaceAlignmentType)System.Math.Clamp(_alignmentType.SelectedIndex, 0, 1)
            : SurfaceAlignmentType.Edge;
        bool vectorConstraint = alignType == SurfaceAlignmentType.Edge && _vectorConstraintCheck.Checked == true;
        bool tanBal = _tangentBalance.Checked == true && alignType == SurfaceAlignmentType.Edge && !vectorConstraint;
        bool scalesLinked = together || tanBal;

        double pStart = System.Math.Clamp(_partialStartNum.Value, 0.0, 0.99);
        double pEnd = System.Math.Clamp(_partialEndNum.Value, pStart + 0.01, 1.0);

        bool autoG3 = _autoScaleG3.Checked == true;
        bool autoG2 = !autoG3 && _autoScaleG2.Checked == true;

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
            Continuity = cont,
            AlignmentType = alignType,
            VectorConstraint = vectorConstraint,
            VectorSpec = _vectorPanel.Spec,
            ShrinkToFit = _shrinkToFitCheck.Checked == true,
            ExtendCos = _extendCosCheck.Checked == true,
            NoCos = _noCosCheck.Checked == true,
            LockPositionRow = _lockPositionRow.Checked == true,
            PositionInfluence = System.Math.Clamp(_posInfluenceNum.Value, 0.0, 1.0),
            ExplicitControl = explicitOn,
            OptimizeCvLayout = _optimizeCvLayoutCheck.Checked == true,
            ExplicitUDegree = explicitOn ? (int)System.Math.Round(_uDegree.Value) : null,
            ExplicitVDegree = explicitOn ? (int)System.Math.Round(_vDegree.Value) : null,
            ExplicitUSpans = explicitOn ? (int)System.Math.Round(_uSpans.Value) : null,
            ExplicitVSpans = explicitOn ? (int)System.Math.Round(_vSpans.Value) : null,
            FairingWeight = System.Math.Clamp(_fairingNum.Value, 0.0, 0.05),
            Blending = _blendingCheck.Checked == true,
            ExtraCvRows = (int)System.Math.Round(_extraCvRows.Value),
            BlendFactor = System.Math.Clamp(_blendFactorNum.Value, -1.0, 1.0),
            OppositeEdgeLock = System.Math.Clamp(_oppositeEdgeLock.SelectedIndex - 1, -1, 3),
            TangentBalance = tanBal,
            AlignStartEndTogether = together,
            StartOuterEdge = (AlignOuterEdgeMode)System.Math.Clamp(_startOuterEdge.SelectedIndex, 0, 1),
            EndOuterEdge = (AlignOuterEdgeMode)System.Math.Clamp(together ? _startOuterEdge.SelectedIndex : _endOuterEdge.SelectedIndex, 0, 1),
            StartSkewAngleDeg = System.Math.Clamp(_startSkewDeg.Value, -75.0, 75.0),
            EndSkewAngleDeg = System.Math.Clamp(together ? _startSkewDeg.Value : _endSkewDeg.Value, -75.0, 75.0),
            StartTangentScale = System.Math.Clamp(_startTanRow.StoredScale, -50.0, 50.0),
            EndTangentScale = System.Math.Clamp(scalesLinked ? _startTanRow.StoredScale : _endTanRow.StoredScale, -50.0, 50.0),
            StartCurvatureScale = System.Math.Clamp(_startCurvRow.StoredScale, -50.0, 50.0),
            EndCurvatureScale = System.Math.Clamp(scalesLinked ? _startCurvRow.StoredScale : _endCurvRow.StoredScale, -50.0, 50.0),
            StartG3Scale = System.Math.Clamp(_startG3Row.StoredScale, -50.0, 50.0),
            EndG3Scale = System.Math.Clamp(scalesLinked ? _startG3Row.StoredScale : _endG3Row.StoredScale, -50.0, 50.0),
            AutoScaleG2 = autoG2,
            AutoScaleG3 = autoG3,
            CustomCvEnabled = _customCvCheck.Checked == true,
            CustomFree3DCvDrag = _customFree3DCheck.Checked == true,
            Partial = _partialCheck.Checked == true,
            PartialStart = pStart,
            PartialEnd = pEnd,
            FlipMasterDirection = _flipMasterDir.Checked == true,
            FlipMasterNormal = _flipMasterNormal.Checked == true,
            FlipTangent = _flipTangentCheck.Checked == true,
            MakeNonRational = _makeNonRationalCheck.Checked == true,
            ModifyMode = (AlignModifyMode)System.Math.Clamp(_modifyMode.SelectedIndex, 0, 1),
            ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(_continuityCheck.SelectedIndex, 0, 4)
        };
    }

    private bool IsEffectiveTangentBalance()
    {
        bool isProject = _masterHasSurface && _alignmentType.SelectedIndex == (int)SurfaceAlignmentType.Project;
        bool isEdgeVector = _masterHasSurface && !isProject && _vectorConstraintCheck.Checked == true;
        return _tangentBalance.Checked == true && !isProject && !isEdgeVector;
    }

    private static void SetSliderAndStepper(Slider slider, NumericStepper stepper, double value, double scale)
    {
        double clamped = System.Math.Clamp(value, stepper.MinValue, stepper.MaxValue);
        stepper.Value = clamped;
        slider.Value = (int)System.Math.Clamp(System.Math.Round(clamped * scale), slider.MinValue, slider.MaxValue);
    }
}
