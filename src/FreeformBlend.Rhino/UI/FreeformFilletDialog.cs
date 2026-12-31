using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Fillet;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Interaction;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact 2-tab (Fillet / Options) 8pt Alias 2026-style modeless Control Window for Surface Fillet.
/// Built on <see cref="AliasControlFormBase"/> and <see cref="ControlWindowPrimitives"/> with
/// <see cref="SliderSettleGuard"/>, pinned structure &amp; S1/S2 G0–G3 diagnostics + Min Radius status,
/// and <c>[↶] [↷] [Defaults]   [Cancel] [Build / Update]</c> button bar.
/// </summary>
public sealed class FreeformFilletDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 346;
    private const int BaseClientHeight = 588;

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private FilletDefinition _definition;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _commitBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;
        _addStationBtn.Enabled = !active;
        _removeStationBtn.Enabled = !active;
        _stationSelector.Enabled = !active;
        _stationUNum.Enabled = !active;
        _stationSizeNum.Enabled = !active;

        if (active)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select Set 1 (Pink) surface(s)";
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
        }
        else
        {
            _statusLabel.TextColor = SystemColors.ControlText;
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _addStationBtn.Enabled = true;
            _removeStationBtn.Enabled = true;
            _stationSelector.Enabled = true;
            _stationUNum.Enabled = true;
            _stationSizeNum.Enabled = true;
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

    public FilletDefinition GetCurrentDefinitionSnapshot()
    {
        FlushPendingEdits();
        return _definition.Clone();
    }
    private readonly SliderSettleGuard _sliderSettleGuard;
    private readonly UITimer _stepperCommitTimer;
    private bool _stepperTypingActive;
    private bool _pendingStepperCommit;
    private Action? _pendingStepperAction;
    private readonly List<FilletSpecifyMode> _currentSpecifyModes = new();
    private double _sizeSliderMax = 50.0;
    private double _bothCenterSliderMax = 50.0;
    private FilletSpecifyMode _lastActiveSpecify = FilletSpecifyMode.TangentOffset;
    private double _lastMeasuredCenterRadius = double.NaN;

    // --- Tab 1: Fillet ---
    // 1. Construction & Section Type
    private readonly DropDown _constructionType = ControlWindowPrimitives.CreateCompactDropDown(
        "Radius", "Arc / Chord", "Existing Theoretical");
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

    private readonly Panel _curvatureSidesPanel = new();
    private readonly DropDown _curvatureSides = ControlWindowPrimitives.CreateCompactDropDown(
        "Both", "Side 1 (Pink)", "Side 2 (Yellow)");

    private readonly DropDown _specifyMode = ControlWindowPrimitives.CreateCompactDropDown("Tangent Offset");

    private readonly Panel _singleSizePanel = new();
    private readonly Label _sizeLabel = ControlWindowPrimitives.MakeLeftLabel("Tan. Offset", 68);
    private readonly Slider _sizeSlider = ControlWindowPrimitives.CreateSmoothSlider(1, 1000, 100);
    private readonly NumericStepper _sizeNum = ControlWindowPrimitives.CreateStepper(
        0.01, 100000.0, 0.5, 3, 66, "Primary fillet size (Radius / Tangent Offset / Center Radius / Chord / Tangent Length)");

    // Dual size rows for Radius + Specify == Both (G1 Tangent / G2 Curvature / G2 Curvature/Arc / G3 Curvature)
    private readonly Panel _bothSizePanel = new();
    private readonly Slider _bothOffsetSlider = ControlWindowPrimitives.CreateSmoothSlider(1, 1000, 100);
    private readonly NumericStepper _bothOffsetNum = ControlWindowPrimitives.CreateStepper(
        0.01, 100000.0, 0.5, 3, 66, "Tangent Offset distance determining contact rails");
    private readonly Slider _bothCenterRadSlider = ControlWindowPrimitives.CreateSmoothSlider(1, 1000, 100);
    private readonly NumericStepper _bothCenterRadNum = ControlWindowPrimitives.CreateStepper(
        0.01, 100000.0, 0.5, 3, 66, "Target cross-section curvature radius at fillet center");
    private readonly Label _effFormFactorLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        Text = "Eff. FF: 1.00"
    };

    private readonly Panel _formFactorPanel = new();
    private readonly Slider _formFactorSlider = ControlWindowPrimitives.CreateSmoothSlider(10, 200, 20);
    private readonly NumericStepper _formFactorNum = ControlWindowPrimitives.CreateStepper(
        0.10, 2.00, 0.05, 2, 60, "Alias Form Factor [0.10..2.00] (1.0 = balanced; lower = sharper, higher = flatter)");

    private readonly Panel _biasPanel = new();
    private readonly Slider _biasSlider = ControlWindowPrimitives.CreateSmoothSlider(-100, 100, 25);
    private readonly NumericStepper _biasNum = ControlWindowPrimitives.CreateStepper(
        0.20, 5.00, 0.05, 2, 60, "Asymmetric contact offset ratio Side 1 / Side 2 [0.20..5.00] (1.0 = symmetric)");

    private readonly Panel _leadPanel = new();
    private readonly Slider _leadSlider = ControlWindowPrimitives.CreateSmoothSlider(-100, 100, 25);
    private readonly NumericStepper _leadNum = ControlWindowPrimitives.CreateStepper(
        0.20, 5.00, 0.05, 2, 60, "Asymmetric shoulder fullness ratio Side 1 / Side 2 [0.20..5.00] (1.0 = balanced)");

    private readonly Panel _minRadiusPanel = new();
    private readonly CheckBox _useMinRadiusCheck = ControlWindowPrimitives.CreateCheckBox(
        "Use Minimum Radius",
        "Automatically increase Form Factor when measured section radius drops below Minimum Radius");
    private readonly NumericStepper _minRadiusNum = ControlWindowPrimitives.CreateStepper(
        0.01, 100000.0, 0.25, 3, 66, "Minimum allowed cross-section radius of curvature");
    private readonly Label _minRadiusStatusLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        Text = "Min R: —"
    };

    // 2. Crown (G0 Chamfer)
    private readonly Panel _crownPanel = new();
    private readonly DropDown _crownMode = ControlWindowPrimitives.CreateCompactDropDown("Off", "Proportional", "Absolute");
    private readonly Panel _crownDetailsPanel = new();
    private readonly Slider _crownSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 500, 50);
    private readonly NumericStepper _crownNum = ControlWindowPrimitives.CreateStepper(0.0, 50.0, 0.01, 3, 60, "Crown height");
    private readonly CheckBox _flipCrownCheck = ControlWindowPrimitives.CreateCheckBox("Flip Crown", "Invert crown bulge direction");
    private readonly Slider _crownShapeSlider = ControlWindowPrimitives.CreateSmoothSlider(20, 200, 20);
    private readonly NumericStepper _crownShapeNum = ControlWindowPrimitives.CreateStepper(0.20, 2.00, 0.05, 2, 60, "Crown shape fullness");
    private readonly Slider _crownPosSlider = ControlWindowPrimitives.CreateSmoothSlider(-100, 100, 25);
    private readonly NumericStepper _crownPosNum = ControlWindowPrimitives.CreateStepper(-1.00, 1.00, 0.05, 2, 60, "Crown peak offset [-1..+1]");

    // 3. Variable Fillets
    private readonly CheckBox _variableFilletsCheck = ControlWindowPrimitives.CreateCheckBox(
        "Variable Fillets",
        "Enable multi-station variable radius along the blue spine (left-click spine to add, right-click dot to remove)");
    private readonly Panel _variablePanel = new();
    private readonly DropDown _stationSelector = ControlWindowPrimitives.CreateCompactDropDown();
    private readonly NumericStepper _stationUNum = ControlWindowPrimitives.CreateStepper(0.0, 1.0, 0.02, 3, 58, "Station normalized U [0..1]");
    private readonly NumericStepper _stationSizeNum = ControlWindowPrimitives.CreateStepper(0.01, 100000.0, 0.5, 3, 64, "Station fillet size");
    private readonly Button _addStationBtn = ControlWindowPrimitives.CreateButton("+ Add", 48, "Insert a new station at midpoint of largest gap");
    private readonly Button _removeStationBtn = ControlWindowPrimitives.CreateButton("− Del", 48, "Remove selected station (requires > 2 stations)");

    // 4. Flow Control / Modify Range (aligned with FreeformBlend)
    private static readonly EdgeAlignMode[] StartEndFlowModes =
    [
        EdgeAlignMode.Default,
        EdgeAlignMode.Edge,
        EdgeAlignMode.ConnectEnds,
        EdgeAlignMode.Extend,
        EdgeAlignMode.Perpendicular
    ];
    private static readonly InteriorFlowMode[] InteriorFlowModes =
    [
        InteriorFlowMode.Free,
        InteriorFlowMode.Default,
        InteriorFlowMode.Edge,
        InteriorFlowMode.Connect,
        InteriorFlowMode.Perpendicular
    ];
    private readonly DropDown _startFlow = ControlWindowPrimitives.CreateCompactDropDown(
        "Default", "Edge Align", "Connect", "Extend", "Perpendicular");
    private readonly DropDown _endFlow = ControlWindowPrimitives.CreateCompactDropDown(
        "Default", "Edge Align", "Connect", "Extend", "Perpendicular");
    private readonly DropDown _interiorFlow = ControlWindowPrimitives.CreateCompactDropDown(
        "Free", "Default", "Edge Align", "Connect", "Perpendicular");
    private readonly CheckBox _modifyRangeCheck = ControlWindowPrimitives.CreateCheckBox(
        "Modify Range",
        "Trim fillet start/end along the spine using 3D blue range arrows or sliders");
    private readonly Panel _rangePanel = new();
    private readonly Slider _rangeStartSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 1000, 100);
    private readonly NumericStepper _rangeStartNum = ControlWindowPrimitives.CreateStepper(0.0, 0.98, 0.01, 3, 58, "Normalized start range [0..1]");
    private readonly Slider _rangeEndSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 1000, 100);
    private readonly NumericStepper _rangeEndNum = ControlWindowPrimitives.CreateStepper(0.02, 1.0, 0.01, 3, 58, "Normalized end range [0..1]");

    // 5. Explicit Control & Output
    private readonly CheckBox _explicitControlCheck = ControlWindowPrimitives.CreateCheckBox(
        "Explicit Control",
        "Specify exact U/V degree and span counts for the fillet surface");
    private readonly Panel _explicitPanel = new();
    private readonly NumericStepper _uDegNum = ControlWindowPrimitives.CreateStepper(1, 9, 1, 0, 46, "U Degree (along spine)");
    private readonly NumericStepper _uSpansNum = ControlWindowPrimitives.CreateStepper(1, 32, 1, 0, 46, "U Spans (along spine)");
    private readonly NumericStepper _vDegNum = ControlWindowPrimitives.CreateStepper(2, 9, 1, 0, 46, "V Degree (cross-section)");
    private readonly NumericStepper _vSpansNum = ControlWindowPrimitives.CreateStepper(1, 8, 1, 0, 46, "V Spans (cross-section)");

    private readonly DropDown _outputType = ControlWindowPrimitives.CreateCompactDropDown("Single Surface", "Multiple Surfaces");
    private readonly Panel _bezierPanel = new();
    private readonly Panel _shortTolPanel = new();
    private readonly CheckBox _bezierCheck = ControlWindowPrimitives.CreateCheckBox(
        "Bezier Surfaces",
        "Solve as strict 1x1 single-span C2 Bezier patches");
    private readonly NumericStepper _shortEdgeTolNum = ControlWindowPrimitives.CreateStepper(
        0.0001, 100.0, 0.005, 4, 62, "Short edge tolerance for merging tiny interior patches");

    // 6. Trimming
    private readonly DropDown _trimType = ControlWindowPrimitives.CreateCompactDropDown("Off", "Curves on Surface", "Trim");
    private readonly Panel _trimSidesPanel = new();
    private readonly CheckBox _trimSide1Check = ControlWindowPrimitives.CreateCheckBox("Trim Side 1 (Pink)", "Trim or create COS on Set 1 faces");
    private readonly CheckBox _trimSide2Check = ControlWindowPrimitives.CreateCheckBox("Trim Side 2 (Yellow)", "Trim or create COS on Set 2 faces");

    // --- Tab 2: Options ---
    private readonly CheckBox _showCombCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Curvature Comb",
        "Display Alias 2025.1 cross-section curvature comb with parent surface extensions");
    private readonly Panel _combOptionsPanel = new();
    private readonly NumericStepper _combCountNum = ControlWindowPrimitives.CreateStepper(1, 15, 1, 0, 56, "Number of cross-section curvature combs along the fillet (1..15)");
    private readonly NumericStepper _combDensityNum = ControlWindowPrimitives.CreateStepper(8, 128, 4, 0, 56, "Curvature comb sample count per cross-section");
    private readonly Slider _combScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(5, 500, 50);
    private readonly NumericStepper _combScaleNum = ControlWindowPrimitives.CreateStepper(0.05, 20.0, 0.1, 2, 56, "Curvature comb visual scale");
    private readonly Slider _combPosSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 1000, 100);
    private readonly NumericStepper _combPosNum = ControlWindowPrimitives.CreateStepper(0.0, 1.0, 0.02, 3, 58, "Curvature comb cross-section U position");

    private readonly CheckBox _showCvHullCheck = ControlWindowPrimitives.CreateCheckBox("Show CV Hull", "Display surface control polygon and CVs");
    private readonly CheckBox _showLabelsCheck = ControlWindowPrimitives.CreateCheckBox("Show Continuity Labels", "Display clickable S1/S2 G0–G3 continuity pills");
    private readonly DropDown _g2Metric = ControlWindowPrimitives.CreateCompactDropDown("Alias (0-1)", "Percent (%)");
    private readonly DropDown _dragUpdate = ControlWindowPrimitives.CreateCompactDropDown("Live", "Wireframe on Drag", "On Release");
    private readonly Slider _dragSensSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _dragSensNum = ControlWindowPrimitives.CreateStepper(0, 100, 1, 0, 52, "0 = 1:1 speed; higher = finer control (Ctrl = 0.15x)");
    private readonly CheckBox _createHistoryCheck = ControlWindowPrimitives.CreateCheckBox("Create History", "Maintain associative construction history with parent surfaces");

    // --- Pinned Footer ---
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo Fillet parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo Fillet parameter change (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Defaults", 56, "Reset Surface Fillet parameters to defaults");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel and close without committing (Esc)");
    private readonly Button _commitBtn = ControlWindowPrimitives.CreateButton("Build", 58, "Commit Surface Fillet (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<FilletDefinition>? ParametersChanged;
    public event Action<FilletDefinition>? SliderDragging;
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

    public FreeformFilletDialog(FilletDefinition initialDefinition, bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);
        _stepperCommitTimer = new UITimer { Interval = 0.50 };
        _stepperCommitTimer.Elapsed += (_, _) => FlushPendingStepperCommit();

        _allDropDowns =
        [
            _constructionType, _sectionType, _curvatureSides, _specifyMode,
            _crownMode, _stationSelector, _startFlow, _endFlow, _interiorFlow,
            _outputType, _trimType, _g2Metric, _dragUpdate
        ];

        _allSteppers =
        [
            _sizeNum, _bothOffsetNum, _bothCenterRadNum, _formFactorNum, _biasNum, _leadNum, _minRadiusNum, _crownNum, _crownShapeNum, _crownPosNum,
            _stationUNum, _stationSizeNum, _rangeStartNum, _rangeEndNum,
            _uDegNum, _uSpansNum, _vDegNum, _vSpansNum, _shortEdgeTolNum,
            _combCountNum, _combDensityNum, _combScaleNum, _combPosNum, _dragSensNum
        ];

        _allSpaceControls =
        [
            _useMinRadiusCheck, _flipCrownCheck, _variableFilletsCheck,
            _modifyRangeCheck, _explicitControlCheck, _bezierCheck, _trimSide1Check, _trimSide2Check,
            _showCombCheck, _showCvHullCheck, _showLabelsCheck, _createHistoryCheck
        ];

        _allButtons =
        [
            _addStationBtn, _removeStationBtn, _undoBtn, _redoBtn, _resetBtn, _cancelBtn, _commitBtn
        ];

        Title = isEditMode ? "Freeform Surface Fillet (Edit)" : "Freeform Surface Fillet Control";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;
        _commitBtn.Text = isEditMode ? "Update" : "Build";

        BuildLayout();
        WireEvents();
        SyncFromDefinition(_definition);
        ApplyAdaptiveSizeAndLocation("Fillet", BaseClientWidth, BaseClientHeight);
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

        _curvatureSidesPanel.Content = ControlWindowPrimitives.MakeLabeledRow("Curvature", _curvatureSides, 74);
        stack.Items.Add(_curvatureSidesPanel);

        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Specify", _specifyMode, 74));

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

        _bothSizePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("Tan. Offset", _bothOffsetSlider, _bothOffsetNum, 68),
                ControlWindowPrimitives.MakeSliderRow("Center Rad.", _bothCenterRadSlider, _bothCenterRadNum, 68),
                _effFormFactorLabel
            }
        };
        stack.Items.Add(_bothSizePanel);

        _formFactorPanel.Content = ControlWindowPrimitives.MakeSliderRow("Form Fact.", _formFactorSlider, _formFactorNum, 68);
        stack.Items.Add(_formFactorPanel);

        _biasPanel.Content = ControlWindowPrimitives.MakeSliderRow("Bias", _biasSlider, _biasNum, 68);
        stack.Items.Add(_biasPanel);

        _leadPanel.Content = ControlWindowPrimitives.MakeSliderRow("Lead", _leadSlider, _leadNum, 68);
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

        // 2. Crown (G0 Chamfer)
        _crownDetailsPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("Crown", _crownSlider, _crownNum, 58),
                _flipCrownCheck,
                ControlWindowPrimitives.MakeSliderRow("Shape", _crownShapeSlider, _crownShapeNum, 58),
                ControlWindowPrimitives.MakeSliderRow("Position", _crownPosSlider, _crownPosNum, 58)
            }
        };
        _crownPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(2, 1, 0, 1),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Chamfer Crown"),
                ControlWindowPrimitives.MakeLabeledRow("Crown Mode", _crownMode, 74),
                _crownDetailsPanel
            }
        };
        stack.Items.Add(_crownPanel);

        // 3. Variable Fillets
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Variable Fillets"));
        stack.Items.Add(_variableFilletsCheck);

        var varTip = new Label
        {
            Text = "Viewport: L-click blue spine to add · drag dot/arc · R-click dot to delete",
            Font = ControlWindowPrimitives.DiagFont,
            TextColor = ControlWindowPrimitives.MutedTextColor
        };
        _variablePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                new TableLayout
                {
                    Spacing = new Size(3, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(_stationSelector, true),
                            new TableCell(_addStationBtn, false),
                            new TableCell(_removeStationBtn, false))
                    }
                },
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("Param U", 48), false),
                            new TableCell(_stationUNum, false),
                            new TableCell(null, true),
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("Size", 28), false),
                            new TableCell(_stationSizeNum, false))
                    }
                },
                varTip
            }
        };
        stack.Items.Add(_variablePanel);

        // 4. Flow Control / Modify Range
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Flow Control / Range"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Start Flow", _startFlow, 74));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("End Flow", _endFlow, 74));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Interior", _interiorFlow, 74));
        stack.Items.Add(_modifyRangeCheck);

        _rangePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(4, 1, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("Start", _rangeStartSlider, _rangeStartNum, 52),
                ControlWindowPrimitives.MakeSliderRow("End", _rangeEndSlider, _rangeEndNum, 52)
            }
        };
        stack.Items.Add(_rangePanel);

        // 5. Surface Structure (unified Ribbon layout: Output Type -> Bezier -> Short Tol -> Explicit Control)
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Surface Structure"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Output Type", _outputType, 74));

        _bezierPanel.Content = new StackLayout
        {
            Padding = new Padding(14, 0, 0, 0),
            Items = { _bezierCheck }
        };
        stack.Items.Add(_bezierPanel);

        _shortTolPanel.Content = ControlWindowPrimitives.MakeLabeledRow("Short Tol", _shortEdgeTolNum, 74, stretchControl: false);
        stack.Items.Add(_shortTolPanel);

        stack.Items.Add(_explicitControlCheck);

        _explicitPanel.Content = new StackLayout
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
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("U Deg", 36), false),
                            new TableCell(_uDegNum, false),
                            new TableCell(null, true),
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("U Spans", 46), false),
                            new TableCell(_uSpansNum, false))
                    }
                },
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("V Deg", 36), false),
                            new TableCell(_vDegNum, false),
                            new TableCell(null, true),
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("V Spans", 46), false),
                            new TableCell(_vSpansNum, false))
                    }
                }
            }
        };
        stack.Items.Add(_explicitPanel);

        // 6. Trimming
        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Trimming"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Trim Type", _trimType, 74));
        _trimSidesPanel.Content = ControlWindowPrimitives.MakeCheckPairRow(_trimSide1Check, _trimSide2Check);
        stack.Items.Add(_trimSidesPanel);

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
            Text = "Click Pink / Yellow 3D arrows to flip quadrant normals.\n" +
                   "Click Start / End 3D Flow badges to cycle Default / Edge Align / Connect / Extend / Perpendicular.\n" +
                   "Click size arrow to type exact value, or drag (Ctrl = 0.15x). Quick right-click commits.",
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
                new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("Count", 44), false),
                            new TableCell(_combCountNum, false),
                            new TableCell(null, true),
                            new TableCell(ControlWindowPrimitives.MakeLeftLabel("Density", 46), false),
                            new TableCell(_combDensityNum, false))
                    }
                },
                ControlWindowPrimitives.MakeSliderRow("Scale", _combScaleSlider, _combScaleNum, 62),
                ControlWindowPrimitives.MakeSliderRow("Position U", _combPosSlider, _combPosNum, 62)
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
                ControlWindowPrimitives.MakeSectionHeader("Cross-Section Curvature Comb"),
                _showCombCheck,
                _combOptionsPanel,
                new Panel { Height = 2 },
                ControlWindowPrimitives.MakeSectionHeader("Display / Diagnostics"),
                ControlWindowPrimitives.MakeCheckPairRow(_showCvHullCheck, _showLabelsCheck),
                ControlWindowPrimitives.MakeLabeledRow("G2 Metric", _g2Metric, 72),
                new Panel { Height = 2 },
                ControlWindowPrimitives.MakeSectionHeader("Interaction / History"),
                ControlWindowPrimitives.MakeLabeledRow("Drag Mode", _dragUpdate, 72),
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
            RefreshSpecifyDropDown(preserveSelection: true);
            OnSpecifyModeSwitched();
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _sectionType.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            RefreshSpecifyDropDown(preserveSelection: true);
            OnSpecifyModeSwitched();
            UpdateExplicitVDegreeBounds();
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _curvatureSides.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateExplicitVDegreeBounds();
            EmitChanged();
        };
        _specifyMode.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            OnSpecifyModeSwitched();
            UpdateConditionalVisibility();
            EmitChanged();
        };

        // Adaptive Size slider <-> stepper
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

        _crownMode.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateCrownLimits();
            UpdateExplicitVDegreeBounds();
            UpdateConditionalVisibility();
            EmitChanged();
        };
        BindLinearSliderAndStepper(_crownSlider, _crownNum, 1000.0);
        _flipCrownCheck.CheckedChanged += (_, _) => EmitChanged();
        BindLinearSliderAndStepper(_crownShapeSlider, _crownShapeNum, 100.0);
        BindLinearSliderAndStepper(_crownPosSlider, _crownPosNum, 100.0);

        _variableFilletsCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_variableFilletsCheck.Checked == true && _definition.Parameters.VariableStations is not { Count: >= 2 })
            {
                double initSize = _bothSizePanel.Visible ? _bothOffsetNum.Value : _sizeNum.Value;
                _definition.Parameters = _definition.Parameters with
                {
                    VariableStations = new List<VariableFilletStation>
                    {
                        new(0.0, initSize),
                        new(1.0, initSize)
                    }
                };
                RefreshStationControls(selectedIndex: 0);
            }
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _stationSelector.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            SyncSelectedStationFields();
        };
        _stationUNum.ValueChanged += (_, _) => EmitStepperChanged(OnStationFieldEdited);
        _stationSizeNum.ValueChanged += (_, _) => EmitStepperChanged(OnStationFieldEdited);
        _addStationBtn.Click += (_, _) => OnAddStationClicked();
        _removeStationBtn.Click += (_, _) => OnRemoveStationClicked();

        _startFlow.SelectedIndexChanged += (_, _) => EmitChanged();
        _endFlow.SelectedIndexChanged += (_, _) => EmitChanged();
        _interiorFlow.SelectedIndexChanged += (_, _) => EmitChanged();

        _modifyRangeCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        BindLinearSliderAndStepper(_rangeStartSlider, _rangeStartNum, 1000.0);
        BindLinearSliderAndStepper(_rangeEndSlider, _rangeEndNum, 1000.0);

        _explicitControlCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateExplicitVDegreeBounds();
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _uDegNum.ValueChanged += (_, _) => EmitStepperChanged();
        _uSpansNum.ValueChanged += (_, _) => EmitStepperChanged();
        _vDegNum.ValueChanged += (_, _) => EmitStepperChanged();
        _vSpansNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateExplicitVDegreeBounds();
            EmitStepperChanged();
        };

        _outputType.SelectedIndexChanged += (_, _) => EmitChanged();
        _bezierCheck.CheckedChanged += (_, _) => EmitChanged();
        _shortEdgeTolNum.ValueChanged += (_, _) => EmitStepperChanged();

        _trimType.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _trimSide1Check.CheckedChanged += (_, _) => EmitChanged();
        _trimSide2Check.CheckedChanged += (_, _) => EmitChanged();

        // Tab 2 options
        _showCombCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _combCountNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitStepperChanged();
        };
        _combDensityNum.ValueChanged += (_, _) => EmitStepperChanged();
        BindLinearSliderAndStepper(_combScaleSlider, _combScaleNum, 100.0);
        BindLinearSliderAndStepper(_combPosSlider, _combPosNum, 1000.0);

        _showCvHullCheck.CheckedChanged += (_, _) => EmitChanged();
        _showLabelsCheck.CheckedChanged += (_, _) => EmitChanged();
        _g2Metric.SelectedIndexChanged += (_, _) => EmitChanged();
        _dragUpdate.SelectedIndexChanged += (_, _) => EmitChanged();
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

    public void SyncFromDefinition(FilletDefinition def)
    {
        _suppressEvents = true;
        _definition = def.Clone();
        var p = _definition.Parameters;

        _constructionType.SelectedIndex = System.Math.Clamp((int)p.ConstructionType, 0, 2);
        _sectionType.SelectedIndex = SectionTypeToIndex(p.SectionType);
        _curvatureSides.SelectedIndex = System.Math.Clamp((int)p.CurvatureSides, 0, 2);

        var effectiveSpecify = p.ResolveEffectiveSpecify();
        RefreshSpecifyDropDown(preserveSelection: false, targetSpecify: effectiveSpecify);
        _lastActiveSpecify = effectiveSpecify;

        _sizeNum.Value = System.Math.Clamp(p.Size, _sizeNum.MinValue, _sizeNum.MaxValue);
        SyncAdaptiveSlider(_sizeSlider, _sizeNum.Value, ref _sizeSliderMax);

        _bothOffsetNum.Value = System.Math.Clamp(p.Size, _bothOffsetNum.MinValue, _bothOffsetNum.MaxValue);
        SyncAdaptiveSlider(_bothOffsetSlider, _bothOffsetNum.Value, ref _sizeSliderMax);

        _bothCenterRadNum.Value = System.Math.Clamp(p.CenterRadius, _bothCenterRadNum.MinValue, _bothCenterRadNum.MaxValue);
        SyncAdaptiveSlider(_bothCenterRadSlider, _bothCenterRadNum.Value, ref _bothCenterSliderMax);

        SetLinearSliderAndStepper(_formFactorSlider, _formFactorNum, p.FormFactor, 100.0);
        SetLogSliderAndStepper(_biasSlider, _biasNum, p.Bias);
        SetLogSliderAndStepper(_leadSlider, _leadNum, p.Lead);
        _useMinRadiusCheck.Checked = p.UseMinimumRadius;
        _minRadiusNum.Value = System.Math.Clamp(p.MinimumRadius, _minRadiusNum.MinValue, _minRadiusNum.MaxValue);

        _crownMode.SelectedIndex = System.Math.Clamp((int)p.CrownMode, 0, 2);
        UpdateCrownLimits();
        SetLinearSliderAndStepper(_crownSlider, _crownNum, p.Crown, 1000.0);
        _flipCrownCheck.Checked = p.FlipCrown;
        SetLinearSliderAndStepper(_crownShapeSlider, _crownShapeNum, p.CrownShape, 100.0);
        SetLinearSliderAndStepper(_crownPosSlider, _crownPosNum, p.CrownPosition, 100.0);

        _variableFilletsCheck.Checked = p.VariableFillets;
        RefreshStationControls(selectedIndex: _stationSelector.SelectedIndex);

        _startFlow.SelectedIndex = System.Math.Max(0, Array.IndexOf(StartEndFlowModes, p.StartFlow));
        _endFlow.SelectedIndex = System.Math.Max(0, Array.IndexOf(StartEndFlowModes, p.EndFlow));
        _interiorFlow.SelectedIndex = System.Math.Max(0, Array.IndexOf(InteriorFlowModes, p.InteriorFlow));
        _modifyRangeCheck.Checked = p.ModifyRange;
        SetLinearSliderAndStepper(_rangeStartSlider, _rangeStartNum, p.RangeStart, 1000.0);
        SetLinearSliderAndStepper(_rangeEndSlider, _rangeEndNum, p.RangeEnd, 1000.0);

        _explicitControlCheck.Checked = p.ExplicitControl;
        _uDegNum.Value = System.Math.Clamp(p.UDegree, 1, 9);
        _uSpansNum.Value = System.Math.Clamp(p.USpans, 1, 32);
        _vSpansNum.Value = System.Math.Clamp(p.VSpans, 1, 8);
        int minVDeg = System.Math.Clamp(p.MinimumVDegree(), 1, 9);
        _vDegNum.MinValue = minVDeg;
        _vDegNum.Value = System.Math.Clamp(p.VDegree, minVDeg, 9);

        _outputType.SelectedIndex = System.Math.Clamp((int)p.OutputType, 0, 1);
        _bezierCheck.Checked = p.BezierSurfaces;
        _shortEdgeTolNum.Value = System.Math.Clamp(p.ShortEdgeTolerance, _shortEdgeTolNum.MinValue, _shortEdgeTolNum.MaxValue);

        _trimType.SelectedIndex = System.Math.Clamp((int)_definition.TrimType, 0, 2);
        _trimSide1Check.Checked = _definition.TrimSide1;
        _trimSide2Check.Checked = _definition.TrimSide2;

        _showCombCheck.Checked = _definition.ShowCurvatureComb;
        _combCountNum.Value = System.Math.Clamp(_definition.CombCount, 1, 15);
        _combDensityNum.Value = System.Math.Clamp(_definition.CombDensity, 8, 128);
        SetLinearSliderAndStepper(_combScaleSlider, _combScaleNum, _definition.CombScale, 100.0);
        SetLinearSliderAndStepper(_combPosSlider, _combPosNum, _definition.CombPositionU, 1000.0);

        _showCvHullCheck.Checked = _definition.ShowControlPolygon;
        _showLabelsCheck.Checked = _definition.ShowContinuityLabels;
        _g2Metric.SelectedIndex = System.Math.Clamp((int)_definition.G2Metric, 0, 1);
        _dragUpdate.SelectedIndex = System.Math.Clamp((int)_definition.DragUpdate, 0, 2);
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
        RhinoFilletOutput? output,
        string? error,
        double modelAbsoluteTolerance)
    {
        if (output is null || output.SolveResult is not { } res)
        {
            _statusLabel.Text = "Surface Fillet solve failed";
            _diagnosticsLabel.Text = error ?? "Unable to solve Surface Fillet.";
            _minRadiusStatusLabel.Text = "Min R: —";
            _effFormFactorLabel.Text = "Eff. FF: —";
            _lastMeasuredCenterRadius = double.NaN;
            return;
        }

        _lastMeasuredCenterRadius = res.MeasuredCenterRadius;
        int patchCount = res.PatchSurfaces is { Count: > 0 } ps ? ps.Count : 1;
        string structTag = $"{patchCount} surf · U deg {res.EffectiveUDegree} ({res.EffectiveUSpans} sp) · V deg {res.EffectiveVDegree} ({res.EffectiveVSpans} sp)";
        string ratTag = res.Surface.IsRational ? " · Rational" : "";
        string loopTag = res.IsClosedLoop ? " · Closed Loop" : "";
        _statusLabel.Text = $"{structTag}{ratTag}{loopTag} · MinR={res.MeasuredMinRadius:F3}";

        bool openEnds = !res.IsClosedLoop;
        _startFlow.Enabled = openEnds;
        _endFlow.Enabled = openEnds;
        _modifyRangeCheck.Enabled = openEnds;
        if (!openEnds)
            _rangePanel.Visible = false;

        var p = _definition.Parameters;
        string centerRText = double.IsFinite(res.MeasuredCenterRadius) && res.MeasuredCenterRadius > 0.0 && res.MeasuredCenterRadius < 1e7
            ? $"{res.MeasuredCenterRadius:F3}"
            : "∞";
        _effFormFactorLabel.Text = res.CenterRadiusAchieved
            ? $"Eff. FF: {res.EffectiveFormFactor:F2} (Center R: {centerRText} ✓)"
            : $"Eff. FF: {res.EffectiveFormFactor:F2} (Clamped · Range [{res.ReachableMinCenterRadius:F2}..{res.ReachableMaxCenterRadius:F2}])";

        var (c1, c2) = p.ResolveSideContinuities();
        string s1Line = FormatSideDiag("S1", c1, res.Side1Metrics, _definition.G2Metric, modelAbsoluteTolerance);
        string s2Line = FormatSideDiag("S2", c2, res.Side2Metrics, _definition.G2Metric, modelAbsoluteTolerance);

        if (p.IsBothSpecifyActive && !res.CenterRadiusAchieved)
        {
            string warn = $"Center R {p.CenterRadius:F3} out of range [{res.ReachableMinCenterRadius:F3}..{res.ReachableMaxCenterRadius:F3}]";
            _minRadiusStatusLabel.Text = $"Measured Min R: {res.MeasuredMinRadius:F3} (at U={res.MeasuredMinRadiusU:F2})";
            _diagnosticsLabel.Text = $"{s1Line}\n{s2Line}\n{warn}";
        }
        else if (p.SupportsMinimumRadius && p.UseMinimumRadius)
        {
            string minState = res.MinRadiusAchieved
                ? (res.MinRadiusAdjusted
                    ? $"Min R: {res.MeasuredMinRadius:F3} ✓ (Auto FF={res.EffectiveFormFactor:F2})"
                    : $"Min R: {res.MeasuredMinRadius:F3} ✓")
                : $"Min R: {res.MeasuredMinRadius:F3} < {p.MinimumRadius:F3} ✗ (FF={res.EffectiveFormFactor:F2})";
            _minRadiusStatusLabel.Text = minState;
            _diagnosticsLabel.Text = $"{s1Line}\n{s2Line}\n{minState}";
        }
        else
        {
            _minRadiusStatusLabel.Text = $"Measured Min R: {res.MeasuredMinRadius:F3} (at U={res.MeasuredMinRadiusU:F2})";
            _diagnosticsLabel.Text = $"{s1Line}\n{s2Line}";
        }
    }

    private static string FormatSideDiag(
        string sideName,
        ContinuityOrder cont,
        BoundaryContinuityMetrics m,
        G2MetricMode g2Metric,
        double modelTol)
    {
        bool ok = FilletDisplayConduit.EvaluateContinuityPass(cont, m, g2Metric, modelTol);
        string mark = ok ? "✓" : "✗";
        string g2Text = g2Metric == G2MetricMode.AliasNormalized
            ? $"{m.MaxCurvatureAliasError:F3}"
            : $"{m.MaxCurvatureRelativeError * 100.0:F1}%";

        return cont switch
        {
            ContinuityOrder.G0 => $"{sideName} G0 {m.MaxPositionError:F4} {mark}",
            ContinuityOrder.G1 => $"{sideName} G0 {m.MaxPositionError:F4} | G1 {m.MaxTangentAngleDeg:F3}° {mark}",
            ContinuityOrder.G2 => $"{sideName} G0 {m.MaxPositionError:F4} | G1 {m.MaxTangentAngleDeg:F3}° | G2 {g2Text} {mark}",
            _ => $"{sideName} G0 {m.MaxPositionError:F4} | G1 {m.MaxTangentAngleDeg:F3}° | G2 {g2Text} | G3 {m.MaxCurvatureRateError:F3} {mark}"
        };
    }

    private void RefreshSpecifyDropDown(bool preserveSelection, FilletSpecifyMode? targetSpecify = null)
    {
        var construction = (FilletConstructionType)System.Math.Clamp(_constructionType.SelectedIndex, 0, 2);
        var section = IndexToSectionType(_sectionType.SelectedIndex);

        FilletSpecifyMode desired = targetSpecify ??
            (preserveSelection && _specifyMode.SelectedIndex >= 0 && _specifyMode.SelectedIndex < _currentSpecifyModes.Count
                ? _currentSpecifyModes[_specifyMode.SelectedIndex]
                : _definition.Parameters.SpecifyMode);

        _currentSpecifyModes.Clear();
        if (construction == FilletConstructionType.Radius)
        {
            if (section == FilletSectionType.G1Circular)
            {
                _currentSpecifyModes.Add(FilletSpecifyMode.Radius);
            }
            else if (section == FilletSectionType.G0Chamfer)
            {
                _currentSpecifyModes.Add(FilletSpecifyMode.TangentOffset);
                _currentSpecifyModes.Add(FilletSpecifyMode.ChordalLength);
            }
            else
            {
                _currentSpecifyModes.Add(FilletSpecifyMode.TangentOffset);
                _currentSpecifyModes.Add(FilletSpecifyMode.CenterRadius);
                _currentSpecifyModes.Add(FilletSpecifyMode.Both);
            }
        }
        else
        {
            _currentSpecifyModes.Add(FilletSpecifyMode.ChordalLength);
            _currentSpecifyModes.Add(FilletSpecifyMode.TangentLength);
        }

        bool prevSuppress = _suppressEvents;
        _suppressEvents = true;
        _specifyMode.Items.Clear();
        foreach (var mode in _currentSpecifyModes)
            _specifyMode.Items.Add(FormatSpecifyName(mode));

        int idx = _currentSpecifyModes.IndexOf(desired);
        _specifyMode.SelectedIndex = idx >= 0 ? idx : 0;
        _specifyMode.Enabled = _currentSpecifyModes.Count > 1;
        UpdateSizeLabel();
        _suppressEvents = prevSuppress;
    }

    private void UpdateSizeLabel()
    {
        var mode = (_specifyMode.SelectedIndex >= 0 && _specifyMode.SelectedIndex < _currentSpecifyModes.Count)
            ? _currentSpecifyModes[_specifyMode.SelectedIndex]
            : FilletSpecifyMode.TangentOffset;

        (_sizeLabel.Text, string tip) = mode switch
        {
            FilletSpecifyMode.Radius => ("Radius", "Circular rolling-ball fillet radius"),
            FilletSpecifyMode.CenterRadius => ("Center Rad.", "Target cross-section radius of curvature at fillet center (v = 0.5)"),
            FilletSpecifyMode.ChordalLength => ("Chord Len.", "Straight-line chord width between contact rails"),
            FilletSpecifyMode.TangentLength => ("Tan. Length", "Distance along each parent tangent from theoretical corner"),
            _ => ("Tan. Offset", "Rolling-ball tangent offset distance")
        };

        _sizeLabel.ToolTip = tip;
        _sizeNum.ToolTip = tip;
    }

    private static string FormatSpecifyName(FilletSpecifyMode mode) => mode switch
    {
        FilletSpecifyMode.Radius => "Radius",
        FilletSpecifyMode.TangentOffset => "Tangent Offset",
        FilletSpecifyMode.CenterRadius => "Center Radius",
        FilletSpecifyMode.Both => "Both",
        FilletSpecifyMode.ChordalLength => "Chordal Length",
        FilletSpecifyMode.TangentLength => "Tangent Length",
        _ => "Tangent Offset"
    };

    private FilletSpecifyMode GetSelectedSpecifyMode() =>
        (_specifyMode.SelectedIndex >= 0 && _specifyMode.SelectedIndex < _currentSpecifyModes.Count)
            ? _currentSpecifyModes[_specifyMode.SelectedIndex]
            : FilletSpecifyMode.TangentOffset;

    private void OnSpecifyModeSwitched()
    {
        var newMode = GetSelectedSpecifyMode();
        var prevMode = _lastActiveSpecify;
        _lastActiveSpecify = newMode;

        bool prevSuppress = _suppressEvents;
        _suppressEvents = true;

        if (newMode == FilletSpecifyMode.Both && prevMode != FilletSpecifyMode.Both)
        {
            if (prevMode == FilletSpecifyMode.CenterRadius)
            {
                double targetCenter = System.Math.Clamp(_sizeNum.Value, _bothCenterRadNum.MinValue, _bothCenterRadNum.MaxValue);
                _bothCenterRadNum.Value = targetCenter;
                SyncAdaptiveSlider(_bothCenterRadSlider, targetCenter, ref _bothCenterSliderMax);

                double nextOffset = _bothOffsetNum.Value > targetCenter * 1.05
                    ? _bothOffsetNum.Value
                    : System.Math.Clamp(targetCenter * 1.35, _bothOffsetNum.MinValue, _bothOffsetNum.MaxValue);
                _bothOffsetNum.Value = nextOffset;
                SyncAdaptiveSlider(_bothOffsetSlider, nextOffset, ref _sizeSliderMax);
            }
            else
            {
                double offsetVal = System.Math.Clamp(_sizeNum.Value, _bothOffsetNum.MinValue, _bothOffsetNum.MaxValue);
                _bothOffsetNum.Value = offsetVal;
                SyncAdaptiveSlider(_bothOffsetSlider, offsetVal, ref _sizeSliderMax);

                // Seed Center Radius cleanly from last measured center radius if available, else ~0.72 * offset.
                double seedCenter = double.IsFinite(_lastMeasuredCenterRadius) && _lastMeasuredCenterRadius > 1e-3 && _lastMeasuredCenterRadius < offsetVal * 1.5
                    ? _lastMeasuredCenterRadius
                    : offsetVal * 0.72;
                seedCenter = System.Math.Clamp(seedCenter, _bothCenterRadNum.MinValue, _bothCenterRadNum.MaxValue);
                _bothCenterRadNum.Value = seedCenter;
                SyncAdaptiveSlider(_bothCenterRadSlider, seedCenter, ref _bothCenterSliderMax);
            }
        }
        else if (prevMode == FilletSpecifyMode.Both && newMode != FilletSpecifyMode.Both)
        {
            double carryVal = newMode == FilletSpecifyMode.CenterRadius
                ? _bothCenterRadNum.Value
                : _bothOffsetNum.Value;
            _sizeNum.Value = System.Math.Clamp(carryVal, _sizeNum.MinValue, _sizeNum.MaxValue);
            SyncAdaptiveSlider(_sizeSlider, _sizeNum.Value, ref _sizeSliderMax);
        }

        UpdateSizeLabel();
        _suppressEvents = prevSuppress;
    }

    private static int SectionTypeToIndex(FilletSectionType section)
    {
        int idx = Array.IndexOf(SectionTypes, section);
        return idx >= 0 ? idx : Array.IndexOf(SectionTypes, FilletSectionType.G2Curvature);
    }

    private static FilletSectionType IndexToSectionType(int index) =>
        SectionTypes[System.Math.Clamp(index, 0, SectionTypes.Length - 1)];

    private void UpdateExplicitVDegreeBounds()
    {
        var section = IndexToSectionType(_sectionType.SelectedIndex);
        var curvSides = (FilletCurvatureSides)System.Math.Clamp(_curvatureSides.SelectedIndex, 0, 2);
        var crownMode = (CrownMode)System.Math.Clamp(_crownMode.SelectedIndex, 0, 2);
        bool explicitOn = _explicitControlCheck.Checked == true;
        int vSpans = (int)System.Math.Clamp(System.Math.Round(_vSpansNum.Value), 1, 8);

        var probe = new FilletParameters
        {
            SectionType = section,
            CurvatureSides = curvSides,
            CrownMode = crownMode,
            ExplicitControl = explicitOn,
            VSpans = vSpans
        };

        int minVDeg = System.Math.Clamp(probe.MinimumVDegree(), 1, 9);
        bool prev = _suppressEvents;
        _suppressEvents = true;
        _vDegNum.MinValue = minVDeg;
        if (_vDegNum.Value < minVDeg)
            _vDegNum.Value = minVDeg;
        _suppressEvents = prev;
    }

    private void UpdateConditionalVisibility()
    {
        var construction = (FilletConstructionType)System.Math.Clamp(_constructionType.SelectedIndex, 0, 2);
        var section = IndexToSectionType(_sectionType.SelectedIndex);
        var specify = GetSelectedSpecifyMode();
        var probe = new FilletParameters { ConstructionType = construction, SectionType = section, SpecifyMode = specify };
        bool supportsFormFactor = probe.SupportsFormFactor;
        bool supportsLead = probe.SupportsLead;
        bool supportsMinRadius = probe.SupportsMinimumRadius;
        bool isBothMode = probe.IsBothSpecifyActive;

        _curvatureSidesPanel.Visible = section is FilletSectionType.G2Curvature
            or FilletSectionType.G2CurvatureArc
            or FilletSectionType.G3Curvature;
        _singleSizePanel.Visible = !isBothMode;
        _bothSizePanel.Visible = isBothMode;
        _formFactorPanel.Visible = supportsFormFactor && !isBothMode;
        _biasPanel.Visible = true;
        _leadPanel.Visible = supportsLead;
        _minRadiusPanel.Visible = supportsMinRadius;
        _minRadiusNum.Enabled = _useMinRadiusCheck.Checked == true;

        _crownPanel.Visible = section == FilletSectionType.G0Chamfer;
        _crownDetailsPanel.Visible = section == FilletSectionType.G0Chamfer && _crownMode.SelectedIndex > 0;

        bool varOn = _variableFilletsCheck.Checked == true;
        _variablePanel.Visible = varOn;
        _sizeSlider.Enabled = !varOn;
        _sizeNum.Enabled = !varOn;
        _bothOffsetSlider.Enabled = !varOn;
        _bothOffsetNum.Enabled = !varOn;
        _bothCenterRadSlider.Enabled = true;
        _bothCenterRadNum.Enabled = true;

        UpdateSizeLabel();
        _rangePanel.Visible = _modifyRangeCheck.Checked == true;

        bool isMultiple = _outputType.SelectedIndex == (int)BlendOutputType.MultipleSurfaces;
        _bezierPanel.Visible = isMultiple;
        _bezierCheck.Enabled = isMultiple;
        _shortTolPanel.Visible = isMultiple;
        _shortEdgeTolNum.Enabled = isMultiple;

        bool isCircular = section == FilletSectionType.G1Circular;
        _vSpansNum.Enabled = !isCircular;
        if (isCircular && System.Math.Abs(_vSpansNum.Value - 1.0) > 1e-6)
        {
            bool prevSup = _suppressEvents;
            _suppressEvents = true;
            _vSpansNum.Value = 1;
            _suppressEvents = prevSup;
        }

        _explicitPanel.Visible = _explicitControlCheck.Checked == true;
        _trimSidesPanel.Visible = _trimType.SelectedIndex > 0;
        _combOptionsPanel.Visible = _showCombCheck.Checked == true;
        bool singleComb = (int)System.Math.Round(_combCountNum.Value) <= 1;
        _combPosSlider.Enabled = singleComb;
        _combPosNum.Enabled = singleComb;
    }

    private void UpdateCrownLimits()
    {
        bool proportional = _crownMode.SelectedIndex == (int)CrownMode.Proportional;
        double maxCrown = proportional ? 0.50 : 50.0;
        _crownNum.MaxValue = maxCrown;
        _crownSlider.MaxValue = (int)System.Math.Round(maxCrown * 1000.0);
        if (_crownNum.Value > maxCrown)
            _crownNum.Value = maxCrown;
    }

    private void RefreshStationControls(int selectedIndex)
    {
        var stations = GetMutableStations();
        bool prev = _suppressEvents;
        _suppressEvents = true;

        _stationSelector.Items.Clear();
        for (int i = 0; i < stations.Count; i++)
            _stationSelector.Items.Add($"#{i + 1}  U={stations[i].ParamU:F2}  R={stations[i].Size:F2}");

        int clampedIdx = System.Math.Clamp(selectedIndex < 0 ? 0 : selectedIndex, 0, stations.Count - 1);
        _stationSelector.SelectedIndex = clampedIdx;
        _removeStationBtn.Enabled = stations.Count > 2;

        SyncSelectedStationFieldsInternal(stations, clampedIdx);
        _suppressEvents = prev;
    }

    private void SyncSelectedStationFields()
    {
        var stations = GetMutableStations();
        int idx = System.Math.Clamp(_stationSelector.SelectedIndex, 0, stations.Count - 1);
        bool prev = _suppressEvents;
        _suppressEvents = true;
        SyncSelectedStationFieldsInternal(stations, idx);
        _suppressEvents = prev;
    }

    private void SyncSelectedStationFieldsInternal(List<VariableFilletStation> stations, int idx)
    {
        if (idx < 0 || idx >= stations.Count)
            return;
        _stationUNum.Value = System.Math.Clamp(stations[idx].ParamU, 0.0, 1.0);
        _stationSizeNum.Value = System.Math.Clamp(stations[idx].Size, _stationSizeNum.MinValue, _stationSizeNum.MaxValue);
    }

    private void OnStationFieldEdited()
    {
        if (_suppressEvents)
            return;

        var stations = GetMutableStations();
        int idx = _stationSelector.SelectedIndex;
        if (idx < 0 || idx >= stations.Count)
            return;

        double newU = System.Math.Clamp(_stationUNum.Value, 0.0, 1.0);
        double newSize = System.Math.Clamp(_stationSizeNum.Value, 0.01, 100000.0);
        stations[idx] = new VariableFilletStation(newU, newSize);
        stations.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));

        _definition.Parameters = _definition.Parameters with { VariableStations = stations };
        int newIdx = stations.FindIndex(s => System.Math.Abs(s.ParamU - newU) < 1e-6 && System.Math.Abs(s.Size - newSize) < 1e-6);
        RefreshStationControls(newIdx >= 0 ? newIdx : idx);
        EmitChanged();
    }

    private void OnAddStationClicked()
    {
        var stations = GetMutableStations();
        double bestGap = -1.0;
        double midU = 0.5;
        for (int i = 0; i < stations.Count - 1; i++)
        {
            double gap = stations[i + 1].ParamU - stations[i].ParamU;
            if (gap > bestGap)
            {
                bestGap = gap;
                midU = 0.5 * (stations[i].ParamU + stations[i + 1].ParamU);
            }
        }

        double evalSize = FilletSectionSolver.EvaluateVariableSize(stations, _sizeNum.Value, midU);
        stations.Add(new VariableFilletStation(midU, System.Math.Clamp(evalSize, 0.01, 100000.0)));
        stations.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));

        _definition.Parameters = _definition.Parameters with { VariableStations = stations };
        int newIdx = stations.FindIndex(s => System.Math.Abs(s.ParamU - midU) < 1e-6);
        RefreshStationControls(newIdx >= 0 ? newIdx : 0);
        EmitChanged();
    }

    private void OnRemoveStationClicked()
    {
        var stations = GetMutableStations();
        int idx = _stationSelector.SelectedIndex;
        if (stations.Count <= 2 || idx < 0 || idx >= stations.Count)
            return;

        stations.RemoveAt(idx);
        _definition.Parameters = _definition.Parameters with { VariableStations = stations };
        RefreshStationControls(System.Math.Min(idx, stations.Count - 1));
        EmitChanged();
    }

    private List<VariableFilletStation> GetMutableStations()
    {
        if (_definition.Parameters.VariableStations is { Count: >= 2 } list)
        {
            var copy = new List<VariableFilletStation>(list);
            copy.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));
            return copy;
        }

        return new List<VariableFilletStation>
        {
            new(0.0, _definition.Parameters.Size),
            new(1.0, _definition.Parameters.Size)
        };
    }

    private static void SyncAdaptiveSlider(Slider slider, double value, ref double sliderMax)
    {
        sliderMax = System.Math.Max(20.0, System.Math.Max(sliderMax, value * 2.0));
        int pos = (int)System.Math.Clamp(System.Math.Round((value / sliderMax) * 1000.0), slider.MinValue, slider.MaxValue);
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

    /// <summary>
    /// Returns the currently keyboard-focused <see cref="NumericStepper"/> (if any) so
    /// <see cref="FilletEditSession"/> can preserve input focus across Rhino viewport redraws.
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

                // Mark keyboard editing active for digits, decimal separators, minus, and deletion
                // so multi-digit typing debounces recompute instead of triggering redraws mid-entry.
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

    private void EmitStepperChanged(Action? customAction = null)
    {
        if (_suppressEvents)
            return;

        bool isKeyboardEditing = _stepperTypingActive || GetFocusedNumericStepper() is not null;
        if (isKeyboardEditing && _stepperTypingActive)
        {
            _pendingStepperCommit = true;
            _pendingStepperAction = customAction;
            _stepperCommitTimer.Stop();
            _stepperCommitTimer.Start();
            return;
        }

        if (customAction is not null)
            customAction();
        else
            EmitChanged();
    }

    private void FlushPendingStepperCommit(bool forceEmit = false)
    {
        _stepperCommitTimer.Stop();
        if (!_pendingStepperCommit && !forceEmit)
            return;

        var action = _pendingStepperAction;
        _pendingStepperCommit = false;
        _pendingStepperAction = null;
        _stepperTypingActive = false;

        if (action is not null)
            action();
        else
            EmitChanged();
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
        double clamped = System.Math.Clamp(value, 0.2, 5.0);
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
        return System.Math.Clamp(System.Math.Pow(5.0, clamped / 100.0), 0.2, 5.0);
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
        var construction = (FilletConstructionType)System.Math.Clamp(_constructionType.SelectedIndex, 0, 2);
        var section = IndexToSectionType(_sectionType.SelectedIndex);
        var curvSides = (FilletCurvatureSides)System.Math.Clamp(_curvatureSides.SelectedIndex, 0, 2);
        FilletSpecifyMode specify = (_specifyMode.SelectedIndex >= 0 && _specifyMode.SelectedIndex < _currentSpecifyModes.Count)
            ? _currentSpecifyModes[_specifyMode.SelectedIndex]
            : FilletSpecifyMode.TangentOffset;

        double rangeStart = System.Math.Clamp(_rangeStartNum.Value, 0.0, 0.98);
        double rangeEnd = System.Math.Clamp(_rangeEndNum.Value, rangeStart + 0.02, 1.0);

        _definition.TrimType = (FilletTrimType)System.Math.Clamp(_trimType.SelectedIndex, 0, 2);
        _definition.TrimSide1 = _trimSide1Check.Checked == true;
        _definition.TrimSide2 = _trimSide2Check.Checked == true;

        _definition.ShowCurvatureComb = _showCombCheck.Checked == true;
        _definition.CombCount = (int)System.Math.Clamp(System.Math.Round(_combCountNum.Value), 1, 15);
        _definition.CombDensity = (int)System.Math.Clamp(System.Math.Round(_combDensityNum.Value), 8, 128);
        _definition.CombScale = System.Math.Clamp(_combScaleNum.Value, 0.05, 20.0);
        _definition.CombPositionU = System.Math.Clamp(_combPosNum.Value, 0.0, 1.0);

        _definition.ShowControlPolygon = _showCvHullCheck.Checked == true;
        _definition.ShowContinuityLabels = _showLabelsCheck.Checked == true;
        _definition.G2Metric = (G2MetricMode)System.Math.Clamp(_g2Metric.SelectedIndex, 0, 1);
        _definition.DragUpdate = (DragUpdateMode)System.Math.Clamp(_dragUpdate.SelectedIndex, 0, 2);
        _definition.DragSensitivity = System.Math.Clamp(_dragSensNum.Value, 0.0, 100.0);
        _definition.AutoUpdateHistory = _createHistoryCheck.Checked == true;

        bool isBothMode = construction == FilletConstructionType.Radius
            && specify == FilletSpecifyMode.Both
            && (new FilletParameters { ConstructionType = construction, SectionType = section, SpecifyMode = specify }).IsBothSpecifyActive;

        var outputType = (BlendOutputType)System.Math.Clamp(_outputType.SelectedIndex, 0, 1);
        bool isMultiple = outputType == BlendOutputType.MultipleSurfaces;

        _definition.Parameters = _definition.Parameters with
        {
            ConstructionType = construction,
            SectionType = section,
            CurvatureSides = curvSides,
            SpecifyMode = specify,
            Size = System.Math.Clamp(isBothMode ? _bothOffsetNum.Value : _sizeNum.Value, 0.01, 100000.0),
            CenterRadius = System.Math.Clamp(_bothCenterRadNum.Value, 0.01, 100000.0),
            FormFactor = System.Math.Clamp(_formFactorNum.Value, 0.10, 2.00),
            Bias = System.Math.Clamp(_biasNum.Value, 0.20, 5.00),
            Lead = System.Math.Clamp(_leadNum.Value, 0.20, 5.00),
            UseMinimumRadius = _useMinRadiusCheck.Checked == true,
            MinimumRadius = System.Math.Clamp(_minRadiusNum.Value, 0.01, 100000.0),
            CrownMode = (CrownMode)System.Math.Clamp(_crownMode.SelectedIndex, 0, 2),
            Crown = System.Math.Clamp(_crownNum.Value, 0.0, _crownNum.MaxValue),
            FlipCrown = _flipCrownCheck.Checked == true,
            CrownShape = System.Math.Clamp(_crownShapeNum.Value, 0.20, 2.00),
            CrownPosition = System.Math.Clamp(_crownPosNum.Value, -1.0, 1.0),
            VariableFillets = _variableFilletsCheck.Checked == true,
            StartFlow = StartEndFlowModes[System.Math.Clamp(_startFlow.SelectedIndex, 0, StartEndFlowModes.Length - 1)],
            EndFlow = StartEndFlowModes[System.Math.Clamp(_endFlow.SelectedIndex, 0, StartEndFlowModes.Length - 1)],
            InteriorFlow = InteriorFlowModes[System.Math.Clamp(_interiorFlow.SelectedIndex, 0, InteriorFlowModes.Length - 1)],
            ModifyRange = _modifyRangeCheck.Checked == true,
            RangeStart = rangeStart,
            RangeEnd = rangeEnd,
            ExplicitControl = _explicitControlCheck.Checked == true,
            UDegree = (int)System.Math.Clamp(System.Math.Round(_uDegNum.Value), 1, 9),
            USpans = (int)System.Math.Clamp(System.Math.Round(_uSpansNum.Value), 1, 32),
            VDegree = (int)System.Math.Clamp(System.Math.Round(_vDegNum.Value), System.Math.Clamp((int)System.Math.Round(_vDegNum.MinValue), 1, 9), 9),
            VSpans = section == FilletSectionType.G1Circular ? 1 : (int)System.Math.Clamp(System.Math.Round(_vSpansNum.Value), 1, 8),
            OutputType = outputType,
            BezierSurfaces = isMultiple && _bezierCheck.Checked == true,
            ShortEdgeTolerance = System.Math.Clamp(_shortEdgeTolNum.Value, 0.0001, 100.0)
        };
    }
}
