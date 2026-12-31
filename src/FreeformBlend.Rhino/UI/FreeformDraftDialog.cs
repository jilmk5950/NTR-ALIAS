using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Draft;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact 2-tab (Draft / Options) 8pt Alias 2026-style modeless Control Window for Multi-Surface Draft.
/// </summary>
public sealed class FreeformDraftDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 340;
    private const int BaseClientHeight = 520;

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private DraftDefinition _definition;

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
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select edge(s) or curve(s) for Multi-Surface Draft";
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
        FlushPendingStepperCommit();
    }

    public DraftDefinition GetCurrentDefinitionSnapshot()
    {
        FlushPendingEdits();
        return _definition.Clone();
    }
    private bool _allHaveSupportSurface;
    private int _chainCount = 1;
    private bool _isClosedLoop;
    private readonly SliderSettleGuard _sliderSettleGuard;
    private readonly UITimer _stepperCommitTimer;
    private bool _stepperTypingActive;
    private bool _pendingStepperCommit;
    private double _lengthSliderMax = 50.0;

    // --- Tab 1: Draft ---
    private readonly DropDown _draftType = ControlWindowPrimitives.CreateCompactDropDown("Normal", "Draft");
    private readonly Label _noSupportHintLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = Color.FromArgb(200, 115, 20),
        Text = "No support surface detected — Normal mode unavailable; using Draft.",
        Wrap = WrapMode.Word
    };
    private readonly Panel _noSupportHintPanel = new();

    private readonly VectorOptionsPanel _vectorPanel = new(includeNormalOption: false, labelWidth: 68);
    private readonly Panel _vectorContainerPanel = new();

    private readonly DropDown _angleMode = ControlWindowPrimitives.CreateCompactDropDown("True Mold Draft", "Vector Tilt");
    private readonly Panel _angleModePanel = new();

    private readonly Slider _lengthSlider = ControlWindowPrimitives.CreateSmoothSlider(1, 1000, 100);
    private readonly NumericStepper _lengthNum = ControlWindowPrimitives.CreateStepper(
        0.01, 100000.0, 0.5, 3, 66, "Flange / draft extrusion length");

    private readonly Slider _angleSlider = ControlWindowPrimitives.CreateSmoothSlider(-890, 890, 100);
    private readonly NumericStepper _angleNum = ControlWindowPrimitives.CreateStepper(
        -89.0, 89.0, 0.5, 2, 66, "Draft angle in degrees (-89..89 in Draft, -180..180 in Normal)");

    // Variable multi-station Draft (Phase 2 S3)
    private readonly CheckBox _variableDraftCheck = ControlWindowPrimitives.CreateCheckBox(
        "Variable Draft", "Enable PCHIP multi-station variable Length & Angle along the chain (Shift+Click curve to add)");
    private readonly Label _multiChainVarHintLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        Text = "Variable Draft & Modify Range are disabled for multiple disjoint chains.",
        Wrap = WrapMode.Word
    };
    private readonly Panel _multiChainVarHintPanel = new();
    private readonly Panel _variableStationPanel = new();
    private readonly DropDown _stationDropDown = ControlWindowPrimitives.CreateCompactDropDown("S1 (u=0.00)", "S2 (u=1.00)");
    private readonly Button _addStationBtn = ControlWindowPrimitives.CreateButton("+", 26, "Add a new variable draft station at midpoint of largest gap");
    private readonly Button _removeStationBtn = ControlWindowPrimitives.CreateButton("-", 26, "Remove selected variable draft station (min 2 stations)");
    private int _selectedStationIdx;

    private readonly CheckBox _flipDirectionCheck = ControlWindowPrimitives.CreateCheckBox(
        "Flip Direction", "Reverse extrusion direction");
    private readonly CheckBox _flipAngleCheck = ControlWindowPrimitives.CreateCheckBox(
        "Flip Angle", "Invert draft tilt angle side");

    private readonly CheckBox _doubleSidedCheck = ControlWindowPrimitives.CreateCheckBox(
        "Double Sided", "Extrude flanges in both positive and negative directions");
    private readonly CheckBox _doubleSidedSingleCheck = ControlWindowPrimitives.CreateCheckBox(
        "Single Surface", "Merge both sides into one continuous V-degree-1 surface");
    private readonly Panel _doubleSidedSinglePanel = new();

    private readonly CheckBox _intersectFlangesCheck = ControlWindowPrimitives.CreateCheckBox(
        "Intersect Flanges", "Trim adjacent G0 corner flanges against their mutual intersection");
    private readonly CheckBox _trimConvertCheck = ControlWindowPrimitives.CreateCheckBox(
        "Trim Convert", "Convert corner-trimmed flanges into clean untrimmed 4-sided surfaces (compatible with Crown)");
    private readonly Panel _trimConvertPanel = new();

    // Modify Range controls (Phase 3 S2, open single chain only)
    private readonly CheckBox _modifyRangeCheck = ControlWindowPrimitives.CreateCheckBox(
        "Modify Range", "Restrict draft to a partial [Start..End] arc-length range on open single chains");
    private readonly Panel _modifyRangePanel = new();
    private readonly Slider _rangeStartSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 980, 100);
    private readonly NumericStepper _rangeStartNum = ControlWindowPrimitives.CreateStepper(
        0.00, 0.98, 0.01, 2, 62, "Normalized arc-length start ratio [0.00..0.98]");
    private readonly Slider _rangeEndSlider = ControlWindowPrimitives.CreateSmoothSlider(20, 1000, 100);
    private readonly NumericStepper _rangeEndNum = ControlWindowPrimitives.CreateStepper(
        0.02, 1.00, 0.01, 2, 62, "Normalized arc-length end ratio [0.02..1.00]");

    // Crown controls (Phase 2 S1)
    private readonly DropDown _crownMode = ControlWindowPrimitives.CreateCompactDropDown("Off", "Proportional", "Absolute");
    private readonly Panel _crownDetailsPanel = new();
    private readonly Slider _crownSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 500, 50);
    private readonly NumericStepper _crownNum = ControlWindowPrimitives.CreateStepper(
        0.0, 0.50, 0.005, 3, 62, "Crown arch height (Proportional ratio or Absolute units)");
    private readonly CheckBox _flipCrownCheck = ControlWindowPrimitives.CreateCheckBox(
        "Flip Crown", "Invert crown bulge direction");
    private readonly Slider _crownShapeSlider = ControlWindowPrimitives.CreateSmoothSlider(20, 200, 20);
    private readonly NumericStepper _crownShapeNum = ControlWindowPrimitives.CreateStepper(
        0.20, 2.00, 0.05, 2, 62, "Crown shape fullness (1.0 = quadratic; <1 sharper, >1 fuller cubic)");
    private readonly Slider _crownPosSlider = ControlWindowPrimitives.CreateSmoothSlider(-100, 100, 25);
    private readonly NumericStepper _crownPosNum = ControlWindowPrimitives.CreateStepper(
        -1.00, 1.00, 0.05, 2, 62, "Crown peak offset along V [-1..+1]");

    // --- Tab 2: Options ---
    private readonly DropDown _outputType = ControlWindowPrimitives.CreateCompactDropDown(
        "Single Surface", "Multiple Surfaces");
    private readonly CheckBox _bezierCheck = ControlWindowPrimitives.CreateCheckBox(
        "Bezier Surfaces", "Solve as strict 1x1 single-span C2 Bezier patches");
    private readonly Panel _bezierPanel = new();

    private readonly CheckBox _explicitControlCheck = ControlWindowPrimitives.CreateCheckBox(
        "Explicit Control", "Specify exact U degree and U span count");
    private readonly Panel _explicitPanel = new();
    private readonly NumericStepper _uDegNum = ControlWindowPrimitives.CreateStepper(
        1, 9, 1, 0, 48, "U Degree along input chain (1..9)");
    private readonly NumericStepper _maxSpansNum = ControlWindowPrimitives.CreateStepper(
        1, SingleSpanBlendSolver.MaxExplicitSpans, 1, 0, 48, "Exact target U spans along input chain");

    private readonly CheckBox _showCvHullCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Control Polygon", "Display orange control hull and yellow CVs");
    private readonly CheckBox _showPullVectorCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Pull Vector", "Display 3D pull direction vector arrow in Draft mode");
    private readonly DropDown _dragUpdate = ControlWindowPrimitives.CreateCompactDropDown(
        "Live", "Wireframe on Drag", "On Release");
    private readonly Slider _dragSensSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _dragSensNum = ControlWindowPrimitives.CreateStepper(
        0, 100, 1, 0, 52, "0 = 1:1 speed; higher = finer control (Ctrl = 0.15x)");
    private readonly CheckBox _createHistoryCheck = ControlWindowPrimitives.CreateCheckBox(
        "Create History", "Maintain associative history with parent curves/surfaces (unchecking keeps Query Edit metadata)");

    // --- Pinned Footer ---
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo Draft parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo Draft parameter change (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Defaults", 56, "Reset Multi-Surface Draft parameters to defaults");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel and close without committing (Esc)");
    private readonly Button _commitBtn = ControlWindowPrimitives.CreateButton("Build", 58, "Commit Multi-Surface Draft (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<DraftDefinition>? ParametersChanged;
    public event Action<DraftDefinition>? SliderDragging;
    public event Action? SliderDragCompleted;
    public event Action? RefreshViewRequested;
    public event Action? PickVectorRequested;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? CancelRequested;
    public event Action? CommitRequested;
    public event Action<int>? SelectedStationChanged;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformDraftDialog(DraftDefinition initialDefinition, bool allHaveSupportSurface, bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        _allHaveSupportSurface = allHaveSupportSurface;
        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);
        _stepperCommitTimer = new UITimer { Interval = 0.50 };
        _stepperCommitTimer.Elapsed += (_, _) => FlushPendingStepperCommit();

        var dropDowns = new List<DropDown> { _draftType, _angleMode, _stationDropDown, _crownMode, _outputType, _dragUpdate };
        dropDowns.AddRange(_vectorPanel.TrackedDropDowns);
        _allDropDowns = dropDowns.ToArray();

        _allSteppers = [_lengthNum, _angleNum, _rangeStartNum, _rangeEndNum, _crownNum, _crownShapeNum, _crownPosNum, _uDegNum, _maxSpansNum, _dragSensNum];

        var spaceControls = new List<Control>
        {
            _variableDraftCheck, _flipDirectionCheck, _flipAngleCheck, _doubleSidedCheck, _doubleSidedSingleCheck,
            _intersectFlangesCheck, _trimConvertCheck, _modifyRangeCheck, _flipCrownCheck, _bezierCheck, _explicitControlCheck,
            _showCvHullCheck, _showPullVectorCheck, _createHistoryCheck
        };
        spaceControls.AddRange(_vectorPanel.TrackedSpaceConsumingControls);
        _allSpaceControls = spaceControls.ToArray();

        var buttons = new List<Button> { _addStationBtn, _removeStationBtn, _undoBtn, _redoBtn, _resetBtn, _cancelBtn, _commitBtn };
        buttons.AddRange(_vectorPanel.TrackedButtons);
        _allButtons = buttons.ToArray();

        Title = isEditMode ? "Freeform Multi-Surface Draft (Edit)" : "Freeform Multi-Surface Draft Control";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;
        _commitBtn.Text = isEditMode ? "Update" : "Build";

        BuildLayout();
        WireEvents();
        SyncFromDefinition(_definition, allHaveSupportSurface);
        ApplyAdaptiveSizeAndLocation("Draft", BaseClientWidth, BaseClientHeight);
    }

    private void BuildLayout()
    {
        var tabs = new TabControl
        {
            Pages =
            {
                BuildDraftTab(),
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

    private TabPage BuildDraftTab()
    {
        var stack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 4,
            Padding = new Padding(5, 5, 5, 5)
        };

        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Draft Type & Direction"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Type", _draftType, 68));

        _noSupportHintPanel.Content = _noSupportHintLabel;
        stack.Items.Add(_noSupportHintPanel);

        _vectorContainerPanel.Content = _vectorPanel;
        stack.Items.Add(_vectorContainerPanel);

        _angleModePanel.Content = ControlWindowPrimitives.MakeLabeledRow("Angle Mode", _angleMode, 68);
        stack.Items.Add(_angleModePanel);

        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Dimensions"));
        stack.Items.Add(_variableDraftCheck);
        _multiChainVarHintPanel.Content = _multiChainVarHintLabel;
        stack.Items.Add(_multiChainVarHintPanel);
        _variableStationPanel.Content = new TableLayout
        {
            Spacing = new Size(3, 0),
            Padding = new Padding(12, 0, 0, 2),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Station", 44), false),
                    new TableCell(_stationDropDown, true),
                    new TableCell(_addStationBtn, false),
                    new TableCell(_removeStationBtn, false))
            }
        };
        stack.Items.Add(_variableStationPanel);
        stack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Length", _lengthSlider, _lengthNum, 56));
        stack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Angle (°)", _angleSlider, _angleNum, 56));
        stack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_flipDirectionCheck, _flipAngleCheck));

        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Flange Options"));
        stack.Items.Add(_doubleSidedCheck);
        _doubleSidedSinglePanel.Content = new StackLayout
        {
            Padding = new Padding(14, 0, 0, 0),
            Items = { _doubleSidedSingleCheck }
        };
        stack.Items.Add(_doubleSidedSinglePanel);
        stack.Items.Add(_intersectFlangesCheck);
        _trimConvertPanel.Content = new StackLayout
        {
            Padding = new Padding(14, 0, 0, 0),
            Items = { _trimConvertCheck }
        };
        stack.Items.Add(_trimConvertPanel);

        stack.Items.Add(_modifyRangeCheck);
        _modifyRangePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(12, 0, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("Start", _rangeStartSlider, _rangeStartNum, 44),
                ControlWindowPrimitives.MakeSliderRow("End", _rangeEndSlider, _rangeEndNum, 44)
            }
        };
        stack.Items.Add(_modifyRangePanel);

        stack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Crown"));
        stack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Crown Mode", _crownMode, 72));
        _crownDetailsPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(8, 1, 0, 0),
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("Crown", _crownSlider, _crownNum, 56),
                _flipCrownCheck,
                ControlWindowPrimitives.MakeSliderRow("Shape", _crownShapeSlider, _crownShapeNum, 56),
                ControlWindowPrimitives.MakeSliderRow("Position", _crownPosSlider, _crownPosNum, 56)
            }
        };
        stack.Items.Add(_crownDetailsPanel);

        return new TabPage
        {
            Text = "Draft",
            Content = ControlWindowPrimitives.CreateVerticalScrollable(stack)
        };
    }

    private TabPage BuildOptionsTab()
    {
        var tipLabel = new Label
        {
            Text = "Viewport: Drag Length tip arrow, Angle rotation arc arrow, or Crown arrow (Ctrl = 0.15x).\n" +
                   "Variable Draft: Shift+Click spine to add station, Shift+Click/Right-Click dot to remove, drag dot to slide (Osnap / Alt off).\n" +
                   "Modify Range: Drag blue Start/End arrows along spine (Osnap / Alt off).\n" +
                   "MultiChain: Click per-chain ○──▶ arrows to flip Angle (Draft) or Normal (Normal). Quick right-click commits.",
            Font = ControlWindowPrimitives.DiagFont,
            TextColor = ControlWindowPrimitives.MutedTextColor,
            Wrap = WrapMode.Word
        };

        _bezierPanel.Content = new StackLayout
        {
            Padding = new Padding(14, 0, 0, 0),
            Items = { _bezierCheck }
        };

        _explicitPanel.Content = new TableLayout
        {
            Spacing = new Size(4, 0),
            Padding = new Padding(14, 1, 0, 2),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("U Deg", 38), false),
                    new TableCell(_uDegNum, false),
                    new TableCell(null, true),
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("U Spans", 52), false),
                    new TableCell(_maxSpansNum, false))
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
                ControlWindowPrimitives.MakeSectionHeader("Display & Control Options"),
                ControlWindowPrimitives.MakeCheckPairRow(_showCvHullCheck, _showPullVectorCheck),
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
        _draftType.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (!_allHaveSupportSurface && _draftType.SelectedIndex == (int)DraftType.Normal)
            {
                _suppressEvents = true;
                _draftType.SelectedIndex = (int)DraftType.Draft;
                _suppressEvents = false;
                return;
            }
            UpdateAngleBounds();
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _vectorPanel.SpecChanged += _ =>
        {
            if (_suppressEvents) return;
            EmitChanged();
        };
        _vectorPanel.RefreshViewRequested += () => RefreshViewRequested?.Invoke();
        _vectorPanel.PickVectorRequested += () => PickVectorRequested?.Invoke();

        _angleMode.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            UpdateAngleBounds();
            _suppressEvents = false;
            EmitChanged();
        };

        // Variable Draft station controls
        _variableDraftCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            bool enable = _variableDraftCheck.Checked == true;
            if (enable)
            {
                var stns = DraftVariableEvaluator.EnsureDefaultStations(_definition.Parameters);
                _definition.Parameters = _definition.Parameters with { VariableDraft = true, VariableStations = stns };
                _selectedStationIdx = System.Math.Clamp(_selectedStationIdx, 0, stns.Count - 1);
            }
            else
            {
                _definition.Parameters = _definition.Parameters with { VariableDraft = false };
            }
            _suppressEvents = true;
            SyncStationControls(_definition.Parameters);
            UpdateConditionalVisibility();
            _suppressEvents = false;
            EmitChanged();
        };
        _stationDropDown.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            int idx = _stationDropDown.SelectedIndex;
            if (idx < 0) return;
            _selectedStationIdx = idx;
            _suppressEvents = true;
            SyncLengthAngleFromSelectedStation(_definition.Parameters);
            _suppressEvents = false;
            SelectedStationChanged?.Invoke(idx);
        };
        _addStationBtn.Click += (_, _) =>
        {
            var stns = DraftVariableEvaluator.EnsureDefaultStations(_definition.Parameters);
            // Insert at midpoint of the widest U gap.
            int bestSeg = 0;
            double bestGap = -1.0;
            for (int i = 0; i < stns.Count - 1; i++)
            {
                double gap = stns[i + 1].ParamU - stns[i].ParamU;
                if (gap > bestGap)
                {
                    bestGap = gap;
                    bestSeg = i;
                }
            }
            double newU = bestGap >= 0.04
                ? 0.5 * (stns[bestSeg].ParamU + stns[bestSeg + 1].ParamU)
                : 0.5;
            DraftVariableEvaluator.EvaluateAtGlobalU(_definition.Parameters with { VariableDraft = true, VariableStations = stns }, newU, out double newL, out double newA);
            stns.Add(new VariableDraftStation(newU, newL, newA));
            stns.Sort(static (a, b) => a.ParamU.CompareTo(b.ParamU));
            int newIdx = stns.FindIndex(s => System.Math.Abs(s.ParamU - newU) < 1e-6);
            if (newIdx < 0) newIdx = 0;
            _selectedStationIdx = newIdx;
            _definition.Parameters = _definition.Parameters with { VariableDraft = true, VariableStations = stns };
            _suppressEvents = true;
            SyncStationControls(_definition.Parameters);
            _suppressEvents = false;
            SelectedStationChanged?.Invoke(newIdx);
            EmitChanged();
        };
        _removeStationBtn.Click += (_, _) =>
        {
            var stns = DraftVariableEvaluator.EnsureDefaultStations(_definition.Parameters);
            if (stns.Count <= 2 || _selectedStationIdx < 0 || _selectedStationIdx >= stns.Count)
                return;
            stns.RemoveAt(_selectedStationIdx);
            _selectedStationIdx = System.Math.Clamp(_selectedStationIdx, 0, stns.Count - 1);
            _definition.Parameters = _definition.Parameters with { VariableStations = stns };
            _suppressEvents = true;
            SyncStationControls(_definition.Parameters);
            _suppressEvents = false;
            SelectedStationChanged?.Invoke(_selectedStationIdx);
            EmitChanged();
        };

        // Adaptive Length slider <-> stepper
        _lengthSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double val = System.Math.Max(0.01, (_lengthSlider.Value / 1000.0) * _lengthSliderMax);
            _lengthNum.Value = System.Math.Clamp(val, _lengthNum.MinValue, _lengthNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _lengthSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _lengthNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            SyncAdaptiveSlider(_lengthSlider, _lengthNum.Value, ref _lengthSliderMax);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        // Angle slider (x10 for 0.1° resolution) <-> stepper
        _angleSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double deg = _angleSlider.Value / 10.0;
            _angleNum.Value = System.Math.Clamp(deg, _angleNum.MinValue, _angleNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _angleSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _angleNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            int sliderVal = (int)System.Math.Round(_angleNum.Value * 10.0);
            _angleSlider.Value = System.Math.Clamp(sliderVal, _angleSlider.MinValue, _angleSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        _flipDirectionCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _flipAngleCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };

        _doubleSidedCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _doubleSidedSingleCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _intersectFlangesCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _trimConvertCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };

        // Modify Range controls
        _modifyRangeCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _rangeStartSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double maxStart = System.Math.Max(0.0, _rangeEndNum.Value - 0.02);
            double val = System.Math.Clamp(_rangeStartSlider.Value / 1000.0, 0.0, maxStart);
            _rangeStartNum.Value = val;
            _rangeStartSlider.Value = System.Math.Clamp((int)System.Math.Round(val * 1000.0), _rangeStartSlider.MinValue, _rangeStartSlider.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _rangeStartSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _rangeStartNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double maxStart = System.Math.Max(0.0, _rangeEndNum.Value - 0.02);
            double val = System.Math.Clamp(_rangeStartNum.Value, 0.0, maxStart);
            _rangeStartNum.Value = val;
            _rangeStartSlider.Value = System.Math.Clamp((int)System.Math.Round(val * 1000.0), _rangeStartSlider.MinValue, _rangeStartSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };
        _rangeEndSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double minEnd = System.Math.Min(1.0, _rangeStartNum.Value + 0.02);
            double val = System.Math.Clamp(_rangeEndSlider.Value / 1000.0, minEnd, 1.0);
            _rangeEndNum.Value = val;
            _rangeEndSlider.Value = System.Math.Clamp((int)System.Math.Round(val * 1000.0), _rangeEndSlider.MinValue, _rangeEndSlider.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _rangeEndSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _rangeEndNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double minEnd = System.Math.Min(1.0, _rangeStartNum.Value + 0.02);
            double val = System.Math.Clamp(_rangeEndNum.Value, minEnd, 1.0);
            _rangeEndNum.Value = val;
            _rangeEndSlider.Value = System.Math.Clamp((int)System.Math.Round(val * 1000.0), _rangeEndSlider.MinValue, _rangeEndSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        // Crown controls
        _crownMode.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            UpdateCrownLimits();
            UpdateConditionalVisibility();
            _suppressEvents = false;
            EmitChanged();
        };
        _crownSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double scale = _crownMode.SelectedIndex == (int)CrownMode.Absolute ? 10.0 : 1000.0;
            _crownNum.Value = System.Math.Clamp(_crownSlider.Value / scale, _crownNum.MinValue, _crownNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _crownSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _crownNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double scale = _crownMode.SelectedIndex == (int)CrownMode.Absolute ? 10.0 : 1000.0;
            _crownSlider.Value = System.Math.Clamp((int)System.Math.Round(_crownNum.Value * scale), _crownSlider.MinValue, _crownSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };
        _flipCrownCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _crownShapeSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _crownShapeNum.Value = System.Math.Clamp(_crownShapeSlider.Value / 100.0, _crownShapeNum.MinValue, _crownShapeNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _crownShapeSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _crownShapeNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _crownShapeSlider.Value = System.Math.Clamp((int)System.Math.Round(_crownShapeNum.Value * 100.0), _crownShapeSlider.MinValue, _crownShapeSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };
        _crownPosSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _crownPosNum.Value = System.Math.Clamp(_crownPosSlider.Value / 100.0, _crownPosNum.MinValue, _crownPosNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _crownPosSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _crownPosNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _crownPosSlider.Value = System.Math.Clamp((int)System.Math.Round(_crownPosNum.Value * 100.0), _crownPosSlider.MinValue, _crownPosSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };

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
        _maxSpansNum.ValueChanged += (_, _) => { if (!_suppressEvents) EmitStepperChanged(); };

        _showCvHullCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _showPullVectorCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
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

    public void SetChainCount(int chainCount) => SetTopologyState(chainCount, _isClosedLoop);

    public void SetTopologyState(int chainCount, bool isClosedLoop)
    {
        int nextChains = System.Math.Max(1, chainCount);
        if (_chainCount == nextChains && _isClosedLoop == isClosedLoop)
            return;
        _chainCount = nextChains;
        _isClosedLoop = isClosedLoop;
        bool prevSuppress = _suppressEvents;
        _suppressEvents = true;
        try
        {
            UpdateConditionalVisibility();
        }
        finally
        {
            _suppressEvents = prevSuppress;
        }
    }

    public void SyncFromDefinition(DraftDefinition def, bool? allHaveSupportSurface = null, Vector3d? resolvedPullVector = null, int? chainCount = null, bool? isClosedLoop = null)
    {
        if (allHaveSupportSurface.HasValue)
            _allHaveSupportSurface = allHaveSupportSurface.Value;
        if (chainCount.HasValue)
            _chainCount = System.Math.Max(1, chainCount.Value);
        if (isClosedLoop.HasValue)
            _isClosedLoop = isClosedLoop.Value;

        _suppressEvents = true;
        try
        {
            _definition = def.Clone();
            var p = _definition.Parameters;

            DraftType effectiveType = (!_allHaveSupportSurface && p.Type == DraftType.Normal)
                ? DraftType.Draft
                : p.Type;
            _draftType.SelectedIndex = (int)effectiveType;
            _vectorPanel.SetSpec(p.PullVector, resolvedPullVector);
            _angleMode.SelectedIndex = (int)p.AngleMode;

            UpdateAngleBounds();

            _variableDraftCheck.Checked = p.VariableDraft;
            SyncStationControls(p);

            _flipDirectionCheck.Checked = p.FlipDirection;
            _flipAngleCheck.Checked = p.FlipAngle;
            _doubleSidedCheck.Checked = p.DoubleSided;
            _doubleSidedSingleCheck.Checked = p.DoubleSidedSingleSurface;
            _intersectFlangesCheck.Checked = p.IntersectFlanges;
            _trimConvertCheck.Checked = p.TrimConvert;

            _modifyRangeCheck.Checked = p.ModifyRange;
            double rStart = System.Math.Clamp(p.RangeStart, 0.0, 0.98);
            double rEnd = System.Math.Clamp(p.RangeEnd, rStart + 0.02, 1.0);
            _rangeStartNum.Value = rStart;
            _rangeStartSlider.Value = System.Math.Clamp((int)System.Math.Round(rStart * 1000.0), _rangeStartSlider.MinValue, _rangeStartSlider.MaxValue);
            _rangeEndNum.Value = rEnd;
            _rangeEndSlider.Value = System.Math.Clamp((int)System.Math.Round(rEnd * 1000.0), _rangeEndSlider.MinValue, _rangeEndSlider.MaxValue);

            _crownMode.SelectedIndex = (int)p.CrownMode;
            UpdateCrownLimits();
            double crownVal = p.CrownMode == CrownMode.Off ? System.Math.Clamp(p.Crown, 0.0, 0.50) : System.Math.Clamp(p.Crown, _crownNum.MinValue, _crownNum.MaxValue);
            double crownScale = p.CrownMode == CrownMode.Absolute ? 10.0 : 1000.0;
            _crownNum.Value = crownVal;
            _crownSlider.Value = System.Math.Clamp((int)System.Math.Round(crownVal * crownScale), _crownSlider.MinValue, _crownSlider.MaxValue);
            _flipCrownCheck.Checked = p.FlipCrown;
            _crownShapeNum.Value = p.EffectiveCrownShape;
            _crownShapeSlider.Value = System.Math.Clamp((int)System.Math.Round(p.EffectiveCrownShape * 100.0), _crownShapeSlider.MinValue, _crownShapeSlider.MaxValue);
            _crownPosNum.Value = p.EffectiveCrownPosition;
            _crownPosSlider.Value = System.Math.Clamp((int)System.Math.Round(p.EffectiveCrownPosition * 100.0), _crownPosSlider.MinValue, _crownPosSlider.MaxValue);

            _outputType.SelectedIndex = (int)p.OutputType;
            _bezierCheck.Checked = p.BezierSurfaces;
            _explicitControlCheck.Checked = p.ExplicitControl;
            _uDegNum.Value = p.EffectiveUDegree;
            _maxSpansNum.Value = p.EffectiveUSpans;

            _showCvHullCheck.Checked = _definition.ShowControlPolygon;
            _showPullVectorCheck.Checked = _definition.ShowPullVector;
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
    /// Selects a variable draft station index from viewport clicks/drags and refreshes Length/Angle readouts.
    /// </summary>
    public void SelectStation(int index)
    {
        if (index < 0) return;
        _selectedStationIdx = index;
        _suppressEvents = true;
        try
        {
            if (_definition.Parameters.VariableDraft)
                SyncStationControls(_definition.Parameters);
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    /// <summary>
    /// Lightweight 60fps UI sync updating only Length, Angle, and Crown controls during viewport handle drags.
    /// </summary>
    public void SyncDragValuesOnly(DraftDefinition def)
    {
        _suppressEvents = true;
        try
        {
            _definition.Parameters = def.Parameters;
            if (def.Parameters.VariableDraft)
            {
                SyncStationControls(def.Parameters);
            }
            else
            {
                double len = def.Parameters.EffectiveLength;
                _lengthNum.Value = System.Math.Clamp(len, _lengthNum.MinValue, _lengthNum.MaxValue);
                SyncAdaptiveSlider(_lengthSlider, _lengthNum.Value, ref _lengthSliderMax);

                double deg = def.Parameters.EffectiveAngleDegrees;
                _angleNum.Value = System.Math.Clamp(deg, _angleNum.MinValue, _angleNum.MaxValue);
                _angleSlider.Value = System.Math.Clamp((int)System.Math.Round(_angleNum.Value * 10.0), _angleSlider.MinValue, _angleSlider.MaxValue);
            }

            if (def.Parameters.CrownMode != CrownMode.Off)
            {
                double crownScale = def.Parameters.CrownMode == CrownMode.Absolute ? 10.0 : 1000.0;
                double crownVal = System.Math.Clamp(def.Parameters.Crown, _crownNum.MinValue, _crownNum.MaxValue);
                _crownNum.Value = crownVal;
                _crownSlider.Value = System.Math.Clamp((int)System.Math.Round(crownVal * crownScale), _crownSlider.MinValue, _crownSlider.MaxValue);
            }

            if (def.Parameters.ModifyRange)
            {
                double rStart = def.Parameters.EffectiveRangeStart;
                double rEnd = def.Parameters.EffectiveRangeEnd;
                _rangeStartNum.Value = rStart;
                _rangeStartSlider.Value = System.Math.Clamp((int)System.Math.Round(rStart * 1000.0), _rangeStartSlider.MinValue, _rangeStartSlider.MaxValue);
                _rangeEndNum.Value = rEnd;
                _rangeEndSlider.Value = System.Math.Clamp((int)System.Math.Round(rEnd * 1000.0), _rangeEndSlider.MinValue, _rangeEndSlider.MaxValue);
            }
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    private void SyncStationControls(DraftParameters p)
    {
        if (p.VariableDraft)
        {
            var stns = DraftVariableEvaluator.EnsureDefaultStations(p);
            _selectedStationIdx = System.Math.Clamp(_selectedStationIdx, 0, stns.Count - 1);
            _stationDropDown.Items.Clear();
            for (int i = 0; i < stns.Count; i++)
                _stationDropDown.Items.Add($"S{i + 1} (u={stns[i].ParamU:F2})");
            _stationDropDown.SelectedIndex = _selectedStationIdx;
            _removeStationBtn.Enabled = stns.Count > 2;
        }
        SyncLengthAngleFromSelectedStation(p);
    }

    private void SyncLengthAngleFromSelectedStation(DraftParameters p)
    {
        double len = p.EffectiveLength;
        double deg = p.EffectiveAngleDegrees;
        if (p.VariableDraft && p.VariableStations is { Count: > 0 } stns)
        {
            int idx = System.Math.Clamp(_selectedStationIdx, 0, stns.Count - 1);
            len = stns[idx].Length;
            deg = stns[idx].AngleDegrees;
        }

        _lengthNum.Value = System.Math.Clamp(len, _lengthNum.MinValue, _lengthNum.MaxValue);
        SyncAdaptiveSlider(_lengthSlider, _lengthNum.Value, ref _lengthSliderMax);

        _angleNum.Value = System.Math.Clamp(deg, _angleNum.MinValue, _angleNum.MaxValue);
        _angleSlider.Value = System.Math.Clamp((int)System.Math.Round(_angleNum.Value * 10.0), _angleSlider.MinValue, _angleSlider.MaxValue);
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

    public void UpdateDiagnostics(RhinoDraftOutput? output, string? error, double modelTol)
    {
        if (output is null || !string.IsNullOrEmpty(error))
        {
            _statusLabel.TextColor = Color.FromArgb(200, 45, 45);
            _statusLabel.Text = "Draft Error";
            _diagnosticsLabel.TextColor = Color.FromArgb(200, 45, 45);
            _diagnosticsLabel.Text = error ?? "Failed to solve Multi-Surface Draft.";
            return;
        }

        _vectorPanel.UpdateResolvedReadout(output.ResolvedPullVector);

        var core = output.CoreResult;
        bool hasWarning = !string.IsNullOrEmpty(output.WarningMessage);
        _statusLabel.TextColor = hasWarning ? Color.FromArgb(205, 125, 15) : Color.FromArgb(30, 145, 75);
        _statusLabel.Text = hasWarning ? "Solved (with warnings)" : "Solved";

        string g0Str = core.MaxBaseG0Error <= System.Math.Max(modelTol, 1e-6)
            ? $"G0 {core.MaxBaseG0Error:F4} ✓"
            : $"G0 {core.MaxBaseG0Error:F4}";
        int maxUDeg = core.MaxUDegree;
        int maxUSpans = core.MaxUSpans;
        int maxVDeg = core.MaxVDegree;
        int maxVSpans = core.MaxVSpans;
        if (output.DisplaySurfaces.Count > 0)
        {
            maxUDeg = 0; maxUSpans = 0; maxVDeg = 0; maxVSpans = 0;
            foreach (var ds in output.DisplaySurfaces)
            {
                if (ds.UDegree > maxUDeg) maxUDeg = ds.UDegree;
                if (ds.USpans > maxUSpans) maxUSpans = ds.USpans;
                if (ds.VDegree > maxVDeg) maxVDeg = ds.VDegree;
                if (ds.VSpans > maxVSpans) maxVSpans = ds.VSpans;
            }
        }

        string cornerStr = (output.CornerTrimSuccessCount > 0 || output.CornerTrimFallbackCount > 0)
            ? $" · Corners: {output.CornerTrimSuccessCount} trimmed" +
              (output.CornerTrimFallbackCount > 0 ? $" / {output.CornerTrimFallbackCount} fallback" : "") +
              (output.TrimConvertSuccessCount > 0 ? $" ({output.TrimConvertSuccessCount} converted)" : "")
            : string.Empty;

        string chainStr = output.ChainCount > 1 ? $"{output.ChainCount} chains · " : string.Empty;
        string rangeStr = (_definition.Parameters.ModifyRange && !output.IsClosedLoop && !output.HasDisjointChains)
            ? $" · Range [{_definition.Parameters.EffectiveRangeStart:F2}..{_definition.Parameters.EffectiveRangeEnd:F2}]"
            : string.Empty;
        string diag = $"{chainStr}{output.Breps.Count} surf · U deg {maxUDeg} ({maxUSpans} sp) · V deg {maxVDeg} ({maxVSpans} sp) · {g0Str}{cornerStr}{rangeStr}";
        if (hasWarning)
            diag += $"\n⚠ {output.WarningMessage}";

        _diagnosticsLabel.TextColor = hasWarning ? Color.FromArgb(190, 110, 15) : ControlWindowPrimitives.MutedTextColor;
        _diagnosticsLabel.Text = diag;
    }

    private void UpdateAngleBounds()
    {
        bool isDraft = _draftType.SelectedIndex == (int)DraftType.Draft;
        bool isVectorTilt = _angleMode.SelectedIndex == (int)DraftAngleMode.VectorTilt;
        double limit = !isDraft ? 180.0 : (isVectorTilt ? 90.0 : 89.0);
        _angleNum.MinValue = -limit;
        _angleNum.MaxValue = limit;
        _angleSlider.MinValue = (int)(-limit * 10);
        _angleSlider.MaxValue = (int)(limit * 10);
        _angleNum.ToolTip = !isDraft
            ? "Flange angle relative to parent surface normal (-180°..180°)"
            : (isVectorTilt
                ? "Draft angle in Vector Tilt mode (-90°..90°)"
                : "Draft angle in True Mold Draft mode (-89°..89° to avoid ±90° cone singularity)");

        if (_angleNum.Value < -limit || _angleNum.Value > limit)
        {
            _angleNum.Value = System.Math.Clamp(_angleNum.Value, -limit, limit);
            _angleSlider.Value = System.Math.Clamp((int)System.Math.Round(_angleNum.Value * 10.0), _angleSlider.MinValue, _angleSlider.MaxValue);
        }
    }

    private void UpdateConditionalVisibility()
    {
        bool isDraft = _draftType.SelectedIndex == (int)DraftType.Draft;
        _noSupportHintPanel.Visible = !_allHaveSupportSurface;
        _vectorContainerPanel.Visible = isDraft;
        _angleModePanel.Visible = isDraft;

        bool dblSided = _doubleSidedCheck.Checked == true;
        _doubleSidedSinglePanel.Visible = dblSided;
        _doubleSidedSingleCheck.Enabled = dblSided;

        bool multiChain = _chainCount > 1;
        _variableDraftCheck.Enabled = !multiChain;
        if (multiChain)
            _variableDraftCheck.Checked = false;
        _multiChainVarHintPanel.Visible = multiChain;
        _variableStationPanel.Visible = !multiChain && _variableDraftCheck.Checked == true;

        bool intersectOn = _intersectFlangesCheck.Checked == true;
        _trimConvertPanel.Visible = intersectOn;
        _trimConvertCheck.Enabled = intersectOn;

        bool rangeAllowed = _chainCount <= 1 && !_isClosedLoop;
        _modifyRangeCheck.Enabled = rangeAllowed;
        if (!rangeAllowed)
            _modifyRangeCheck.Checked = false;
        _modifyRangePanel.Visible = rangeAllowed && _modifyRangeCheck.Checked == true;

        _crownDetailsPanel.Visible = _crownMode.SelectedIndex != (int)CrownMode.Off;

        bool multiSurf = _outputType.SelectedIndex == (int)BlendOutputType.MultipleSurfaces;
        _bezierPanel.Visible = multiSurf;
        _bezierCheck.Enabled = multiSurf;

        _explicitPanel.Visible = _explicitControlCheck.Checked == true;
    }

    private void UpdateCrownLimits()
    {
        bool isAbs = _crownMode.SelectedIndex == (int)CrownMode.Absolute;
        double max = isAbs ? 50.0 : 0.50;
        double scale = isAbs ? 10.0 : 1000.0;
        _crownNum.MinValue = 0.0;
        _crownNum.MaxValue = max;
        _crownNum.Increment = isAbs ? 0.1 : 0.005;
        _crownNum.DecimalPlaces = isAbs ? 2 : 3;
        _crownNum.Value = System.Math.Clamp(_crownNum.Value, 0.0, max);
        _crownSlider.Value = System.Math.Clamp((int)System.Math.Round(_crownNum.Value * scale), _crownSlider.MinValue, _crownSlider.MaxValue);
    }

    private DraftDefinition ReadDefinitionFromUi()
    {
        var updated = _definition.Clone();
        DraftType chosenType = (!_allHaveSupportSurface && _draftType.SelectedIndex == (int)DraftType.Normal)
            ? DraftType.Draft
            : (DraftType)System.Math.Clamp(_draftType.SelectedIndex, 0, 1);

        bool varDraft = _chainCount <= 1 && _variableDraftCheck.Checked == true;
        List<VariableDraftStation>? varStations = null;
        double baseLen = System.Math.Max(0.01, _lengthNum.Value);
        double baseAng = _angleNum.Value;
        if (varDraft)
        {
            varStations = DraftVariableEvaluator.EnsureDefaultStations(updated.Parameters);
            int idx = System.Math.Clamp(_selectedStationIdx, 0, varStations.Count - 1);
            varStations[idx] = varStations[idx] with { Length = baseLen, AngleDegrees = baseAng };
        }

        var outputType = (BlendOutputType)System.Math.Clamp(_outputType.SelectedIndex, 0, 1);
        bool isMultiple = outputType == BlendOutputType.MultipleSurfaces;

        updated.Parameters = updated.Parameters with
        {
            Type = chosenType,
            AngleMode = (DraftAngleMode)System.Math.Clamp(_angleMode.SelectedIndex, 0, 1),
            PullVector = _vectorPanel.Spec,
            Length = varDraft ? updated.Parameters.Length : baseLen,
            AngleDegrees = varDraft ? updated.Parameters.AngleDegrees : baseAng,
            VariableDraft = varDraft,
            VariableStations = varDraft ? varStations : updated.Parameters.VariableStations,
            FlippedChainIndices = _definition.Parameters.FlippedChainIndices,
            FlipDirection = _flipDirectionCheck.Checked == true,
            FlipAngle = _flipAngleCheck.Checked == true,
            DoubleSided = _doubleSidedCheck.Checked == true,
            DoubleSidedSingleSurface = _doubleSidedSingleCheck.Checked == true,
            IntersectFlanges = _intersectFlangesCheck.Checked == true,
            TrimConvert = _trimConvertCheck.Checked == true,
            ModifyRange = _chainCount <= 1 && !_isClosedLoop && _modifyRangeCheck.Checked == true,
            RangeStart = System.Math.Clamp(_rangeStartNum.Value, 0.0, 0.98),
            RangeEnd = System.Math.Clamp(_rangeEndNum.Value, System.Math.Clamp(_rangeStartNum.Value, 0.0, 0.98) + 0.02, 1.0),
            OutputType = outputType,
            BezierSurfaces = isMultiple && _bezierCheck.Checked == true,
            ExplicitControl = _explicitControlCheck.Checked == true,
            UDegree = System.Math.Clamp((int)System.Math.Round(_uDegNum.Value), 1, 9),
            USpans = System.Math.Clamp((int)System.Math.Round(_maxSpansNum.Value), 1, SingleSpanBlendSolver.MaxExplicitSpans),
            CrownMode = (CrownMode)System.Math.Clamp(_crownMode.SelectedIndex, 0, 2),
            Crown = System.Math.Max(0.0, _crownNum.Value),
            FlipCrown = _flipCrownCheck.Checked == true,
            CrownShape = System.Math.Clamp(_crownShapeNum.Value, 0.20, 2.00),
            CrownPosition = System.Math.Clamp(_crownPosNum.Value, -1.0, 1.0)
        };

        updated.ShowControlPolygon = _showCvHullCheck.Checked == true;
        updated.ShowPullVector = _showPullVectorCheck.Checked == true;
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

    private static void SyncAdaptiveSlider(Slider slider, double value, ref double currentMax)
    {
        if (value > currentMax * 0.92)
            currentMax = System.Math.Max(value * 1.6, 10.0);
        else if (value < currentMax * 0.15 && currentMax > 50.0)
            currentMax = System.Math.Max(value * 4.0, 50.0);

        int pos = (int)System.Math.Round((value / currentMax) * 1000.0);
        slider.Value = System.Math.Clamp(pos, slider.MinValue, slider.MaxValue);
    }

    protected override void OnClosed(EventArgs e)
    {
        _sliderSettleGuard.Dispose();
        _stepperCommitTimer.Stop();
        _stepperCommitTimer.Dispose();
        base.OnClosed(e);
    }
}
