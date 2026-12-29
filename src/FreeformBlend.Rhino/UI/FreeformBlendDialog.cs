using System;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using Rhino.UI;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact, fixed-size 3-tab modeless Control Window (Blend / Flow &amp; Surf / Options)
/// aligned with native Rhino 9 styling, single-line typography, automatic light/dark theme
/// adaptation, DPI/screen-bounds clamping, and persistent window position across sessions.
/// </summary>
public sealed class FreeformBlendDialog : Form
{
    private const int BaseClientWidth = 320;
    private const int BaseClientHeight = 492;
    private const int CompactControlHeight = 21;
    private const int CompactButtonHeight = 22;

    private static readonly Font UiFont = SystemFonts.Default(8f);
    private static readonly Font UiBoldFont = SystemFonts.Bold(8f);
    private static readonly Font SectionFont = SystemFonts.Bold(7.5f);
    private static readonly Font DiagFont = SystemFonts.Default(7.5f);

    private bool _suppressEvents;
    private bool _hasShown;
    private bool _windowFocused;
    private bool _preSelectionMode;
    private bool? _side1HasSurfaceFromOutput;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _applyBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;
        _customSmoothBtn.Enabled = !active;
        _customResetBtn.Enabled = !active;

        if (active)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            try
            {
                var p = _definition.Parameters;
                _side1Cont.SelectedIndex = (int)p.Side1Continuity;
                _side2Cont.SelectedIndex = (int)p.Side2Continuity;
                _flipSide1Tan.Checked = p.FlipSide1Tangent;
                _flipSide2Tan.Checked = p.FlipSide2Tangent;
                ApplySideContinuityAvailability(side1HasSurface: true, side2HasSurface: true);
                UpdateConditionalVisibility();
            }
            finally
            {
                _suppressEvents = prev;
            }
            _spanStatusLabel.TextColor = FreeformBlend.Rhino.Shared.ControlWindowPrimitives.PreSelectionStatusColor;
            _spanStatusLabel.Text = prompt ?? "Select Side 1 edge(s) or curve(s)";
            _cvStatusLabel.Text = string.Empty;
            _diagnosticsLabel.TextColor = FreeformBlend.Rhino.Shared.ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = FreeformBlend.Rhino.Shared.ControlWindowPrimitives.PreSelectionHintText;
        }
        else
        {
            _spanStatusLabel.TextColor = SystemColors.ControlText;
            _diagnosticsLabel.TextColor = SystemColors.ControlText;
            _customSmoothBtn.Enabled = true;
            _customResetBtn.Enabled = true;
        }
    }

    public void SetPreSelectionPrompt(string prompt)
    {
        if (!_preSelectionMode)
            return;

        _spanStatusLabel.TextColor = FreeformBlend.Rhino.Shared.ControlWindowPrimitives.PreSelectionStatusColor;
        _spanStatusLabel.Text = prompt;
        _diagnosticsLabel.Text = FreeformBlend.Rhino.Shared.ControlWindowPrimitives.PreSelectionHintText;
    }

    public BlendDefinition GetCurrentDefinitionSnapshot()
    {
        SyncDefinitionFromControls();
        return _definition.Clone();
    }
    private bool? _side2HasSurfaceFromOutput;
    private Point? _initialTargetLocation;
    private Point? _lastValidLocation;
    private BlendDefinition _definition;

    // 1. Continuity, Tangent Reversal & Per-Side Parent Trim
    private readonly DropDown _side1Cont = CreateContinuityDropDown();
    private readonly DropDown _side2Cont = CreateContinuityDropDown();
    private readonly CheckBox _flipSide1Tan = CreateCheckBox(
        "Flip Tan",
        "Reverse Side 1 cross-tangent direction 180° (or click the red arrow in viewport)");
    private readonly CheckBox _trimSide1 = CreateCheckBox(
        "Trim",
        "Trim Side 1 parent surface along the blend contact curve on Build/Update");
    private readonly CheckBox _flipSide2Tan = CreateCheckBox(
        "Flip Tan",
        "Reverse Side 2 cross-tangent direction 180° (or click the red arrow in viewport)");
    private readonly CheckBox _trimSide2 = CreateCheckBox(
        "Trim",
        "Trim Side 2 parent surface along the blend contact curve on Build/Update");

    // 2. Blend Control (Shape vs Form Factor vs Custom VSR)
    private readonly DropDown _blendControl = CreateBlendControlDropDown();
    private readonly Panel _shapePanel = new();
    private readonly Panel _formFactorPanel = new();
    private readonly Panel _customPanel = new();
    private readonly CheckBox _lockShape = CreateCheckBox("Lock Shape Controls");
    private readonly Slider _shape1Slider = CreateSmoothSlider(10, 400, 50);
    private readonly NumericStepper _shape1Num = CreateStepper(0.10, 4.00, 0.05, 2, 56);
    private readonly Slider _shape2Slider = CreateSmoothSlider(10, 400, 50);
    private readonly NumericStepper _shape2Num = CreateStepper(0.10, 4.00, 0.05, 2, 56);
    private readonly Slider _unifiedFfSlider = CreateSmoothSlider(10, 200, 50);
    private readonly NumericStepper _unifiedFfNum = CreateStepper(0.10, 2.00, 0.05, 2, 56);

    // 2c. Custom (VSR) Direct Manipulation controls
    private readonly NumericStepper _customS1StartAng = CreateStepper(-75, 75, 1.0, 1, 44, "Side 1 Start Angle (°)");
    private readonly NumericStepper _customS1EndAng = CreateStepper(-75, 75, 1.0, 1, 44, "Side 1 End Angle (°)");
    private readonly NumericStepper _customS2StartAng = CreateStepper(-75, 75, 1.0, 1, 44, "Side 2 Start Angle (°)");
    private readonly NumericStepper _customS2EndAng = CreateStepper(-75, 75, 1.0, 1, 44, "Side 2 End Angle (°)");
    private readonly NumericStepper _customS1StartScale = CreateStepper(0.15, 3.00, 0.05, 2, 56, "Side 1 Start Scale");
    private readonly NumericStepper _customS1MidScale = CreateStepper(0.15, 3.00, 0.05, 2, 56, "Side 1 Mid Scale");
    private readonly NumericStepper _customS1EndScale = CreateStepper(0.15, 3.00, 0.05, 2, 56, "Side 1 End Scale");
    private readonly NumericStepper _customS2StartScale = CreateStepper(0.15, 3.00, 0.05, 2, 56, "Side 2 Start Scale");
    private readonly NumericStepper _customS2MidScale = CreateStepper(0.15, 3.00, 0.05, 2, 56, "Side 2 Mid Scale");
    private readonly NumericStepper _customS2EndScale = CreateStepper(0.15, 3.00, 0.05, 2, 56, "Side 2 End Scale");
    private readonly CheckBox _customLockScaleCheck = CreateCheckBox(
        "Lock S1/S2 Scale",
        "Sync Side 1 & Side 2 scale handles symmetrically at Start / Mid / End (hold Shift to scale all 6)");
    private readonly CheckBox _customFree3DCheck = CreateCheckBox(
        "Free 3D CV",
        "Free 3D CV Drag (Unlock G1/G2 constraints)");
    private readonly Button _customSmoothBtn = CreateButton("Smooth CVs");
    private readonly Button _customResetBtn = CreateButton("Reset Custom");

    // 3. Explicit Control
    private readonly CheckBox _explicitControlCheck = CreateCheckBox("Explicit");
    private readonly Panel _explicitPanel = new();
    private readonly NumericStepper _uDegree = CreateStepper(1, 9, 1, 0, 44, "U Degree");
    private readonly NumericStepper _uSpans = CreateStepper(1, FreeformBlend.Core.Solver.SingleSpanBlendSolver.MaxExplicitSpans, 1, 0, 44, "U Spans");
    private readonly NumericStepper _vDegree = CreateStepper(1, 9, 1, 0, 44, "V Degree");
    private readonly NumericStepper _vSpans = CreateStepper(1, FreeformBlend.Core.Solver.SingleSpanBlendSolver.MaxExplicitSpans, 1, 0, 44, "V Spans");
    private readonly NumericStepper _fairingNum = CreateStepper(0.000, 0.050, 0.002, 3, 60, "U Fairing Weight");

    // 4. Crown Mode
    private readonly DropDown _crownMode = CreateCrownModeDropDown();
    private readonly CheckBox _flipCrown = CreateCheckBox("Flip", "Flip Crown Direction");
    private readonly Panel _crownOptionsPanel = new();
    private readonly Slider _crownValueSlider = CreateSmoothSlider(0, 250, 50);
    private readonly NumericStepper _crownValueNum = CreateStepper(0.00, 0.50, 0.02, 3, 58, "Crown Value");
    private readonly Slider _crownShapeSlider = CreateSmoothSlider(20, 200, 30);
    private readonly NumericStepper _crownShapeNum = CreateStepper(0.20, 2.00, 0.05, 2, 58, "Crown Shape");
    private readonly Slider _crownPosSlider = CreateSmoothSlider(-100, 100, 50);
    private readonly NumericStepper _crownPosNum = CreateStepper(-1.00, 1.00, 0.05, 2, 58, "Crown Position (-1 to +1)");

    // 5. Modify Parameter
    private readonly CheckBox _modifyParamCheck = CreateCheckBox("Modify Parameter");
    private readonly Panel _modifyParamPanel = new();
    private readonly Slider _param1Slider = CreateSmoothSlider(0, 90, 15);
    private readonly NumericStepper _param1Num = CreateStepper(0.00, 0.90, 0.02, 2, 54);
    private readonly Slider _param2Slider = CreateSmoothSlider(0, 90, 15);
    private readonly NumericStepper _param2Num = CreateStepper(0.00, 0.90, 0.02, 2, 54);

    // 6. Flow Control (Tab 2)
    private readonly DropDown _startFlow = CreateFlowControlDropDown();
    private readonly DropDown _interiorFlow = CreateInteriorFlowDropDown();
    private readonly DropDown _endFlow = CreateFlowControlDropDown();
    private readonly CheckBox _modifyRangeCheck = CreateCheckBox("Modify Range");
    private readonly Panel _modifyRangePanel = new();
    private readonly NumericStepper _r1Start = CreateStepper(0.0, 0.98, 0.02, 2, 62, "Side 1 Range Start");
    private readonly NumericStepper _r1End = CreateStepper(0.02, 1.0, 0.02, 2, 62, "Side 1 Range End");
    private readonly NumericStepper _r2Start = CreateStepper(0.0, 0.98, 0.02, 2, 62, "Side 2 Range Start");
    private readonly NumericStepper _r2End = CreateStepper(0.02, 1.0, 0.02, 2, 62, "Side 2 Range End");
    private readonly CheckBox _flipSide1 = CreateCheckBox("Flip Side 1");
    private readonly CheckBox _flipSide2 = CreateCheckBox("Flip Side 2");

    // 7. Surface Structure (Tab 2)
    private readonly DropDown _outputType = CreateOutputTypeDropDown();
    private readonly CheckBox _bezierSurfacesCheck = CreateCheckBox("Bezier Surfaces");
    private readonly CheckBox _exactCvCheck = CreateCheckBox("Exact CV-to-CV", "Exact CV-to-CV (Untrimmed)");
    private readonly NumericStepper _shortEdgeTol = CreateStepper(0.0001, 100.0, 0.01, 4, 72, "Short Edge Tolerance (mm)");

    // 8. Control Options (Tab 3)
    private readonly CheckBox _createHistoryCheck = CreateCheckBox("Create History");
    private readonly CheckBox _showCvHullCheck = CreateCheckBox("Show CV Hull");
    private readonly CheckBox _continuityCheck = CreateCheckBox("Continuity Check");
    private readonly DropDown _g2Metric = CreateG2MetricDropDown();
    private readonly DropDown _dragUpdate = CreateDragUpdateDropDown();
    private readonly Slider _dragSensSlider = CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _dragSensNum = CreateStepper(
        0, 100, 1, 0, 52,
        "0 = default 1:1 speed; higher = finer / slower control (Ctrl = extra 0.15x)");

    // Pinned Footer Status & Buttons
    private readonly Label _spanStatusLabel = new() { Font = UiBoldFont, VerticalAlignment = VerticalAlignment.Center };
    private readonly Label _cvStatusLabel = new()
    {
        Font = DiagFont,
        Wrap = WrapMode.None,
        TextAlignment = TextAlignment.Right,
        VerticalAlignment = VerticalAlignment.Center,
        TextColor = Color.FromArgb(40, 145, 225)
    };
    private readonly Label _diagnosticsLabel = new() { Font = DiagFont, Wrap = WrapMode.Word };
    private readonly Button _undoBtn = CreateButton("↶", 26, "Undo blend parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = CreateButton("↷", 26, "Redo blend parameter change (Ctrl+Y)");
    private readonly Button _defaultsBtn = CreateButton(
        "Defaults",
        56,
        "Reset Control Options preferences & blend parameters to factory defaults");
    private readonly Button _cancelBtn = CreateButton("Cancel", 54);
    private readonly Button _applyBtn = CreateButton("Build", 60);
    private readonly DropDown[] _allDropDowns;

    // Reliable release detector for WPF Sliders (whose internal Thumb can swallow Eto MouseUp).
    private readonly UITimer _sliderSettleTimer = new() { Interval = 0.04 };
    private bool _sliderDragActive;

    public event Action<BlendDefinition>? ParametersChanged;
    public event Action<BlendDefinition>? SliderDragging;
    public event Action? SliderDragCompleted;
    public event Action<double>? SensitivityChanged;
    public event Action? SmoothCvsRequested;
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

    public FreeformBlendDialog(BlendDefinition initialDefinition, bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        _allDropDowns =
        [
            _side1Cont,
            _side2Cont,
            _blendControl,
            _crownMode,
            _startFlow,
            _interiorFlow,
            _endFlow,
            _outputType,
            _g2Metric,
            _dragUpdate
        ];

        Title = isEditMode ? "Freeform Blend (Edit)" : "Freeform Blend Control";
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
        var tabs = new TabControl
        {
            Pages =
            {
                BuildBlendTab(),
                BuildFlowAndSurfaceTab(),
                BuildOptionsTab()
            }
        };
        ApplyCompactWpfFont(tabs, 10.67); // 8pt in WPF DIP (8 * 96 / 72)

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

        var statusRow = new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_spanStatusLabel, false),
                    new TableCell(_cvStatusLabel, true))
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
                MakeDivider(),
                statusRow,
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

    private TabPage BuildBlendTab()
    {
        var stack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 4,
            Padding = new Padding(5, 5, 5, 4)
        };

        // Row 1: S1 & S2 Continuity on a single compact line
        stack.Items.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(MakeBoldLabel("S1", 16), false),
                    new TableCell(_side1Cont, true),
                    new TableCell(new Panel { Width = 3 }, false),
                    new TableCell(MakeBoldLabel("S2", 16), false),
                    new TableCell(_side2Cont, true))
            }
        });

        // Row 1b: 180-degree Cross-Tangent Reversal + Per-Side Trim directly beneath S1 & S2
        var s1ActionGroup = new TableLayout
        {
            Spacing = new Size(6, 0),
            Rows = { new TableRow(new TableCell(_flipSide1Tan, false), new TableCell(_trimSide1, false), new TableCell(null, true)) }
        };
        var s2ActionGroup = new TableLayout
        {
            Spacing = new Size(6, 0),
            Rows = { new TableRow(new TableCell(_flipSide2Tan, false), new TableCell(_trimSide2, false), new TableCell(null, true)) }
        };
        stack.Items.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(s1ActionGroup, true),
                    new TableCell(new Panel { Width = 3 }, false),
                    new TableCell(s2ActionGroup, true))
            }
        });

        // Row 2: Blend Control mode
        stack.Items.Add(MakeLabeledRow("Control", _blendControl, labelWidth: 46));

        // 2a. Shape controls
        _shapePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(0, 1, 0, 1),
            Items =
            {
                _lockShape,
                MakeSliderRow("Side 1", _shape1Slider, _shape1Num, labelWidth: 46),
                MakeSliderRow("Side 2", _shape2Slider, _shape2Num, labelWidth: 46)
            }
        };
        stack.Items.Add(_shapePanel);

        // 2b. Unified Form Factor (shown in Form Factor & Custom VSR modes)
        _formFactorPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Padding = new Padding(0, 1, 0, 1),
            Items = { MakeSliderRow("Form F.", _unifiedFfSlider, _unifiedFfNum, labelWidth: 46) }
        };
        stack.Items.Add(_formFactorPanel);

        // 2c. Custom (VSR) Direct Manipulation controls
        var angRow = new TableLayout
        {
            Spacing = new Size(2, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(MakeLeftLabel("Ang S1", 36), false),
                    new TableCell(_customS1StartAng, false),
                    new TableCell(_customS1EndAng, false),
                    new TableCell(new Panel { Width = 2 }, false),
                    new TableCell(MakeLeftLabel("S2", 15), false),
                    new TableCell(_customS2StartAng, false),
                    new TableCell(_customS2EndAng, false),
                    new TableCell(null, true))
            }
        };

        var customButtonsRow = new TableLayout
        {
            Spacing = new Size(6, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_customSmoothBtn, true),
                    new TableCell(_customResetBtn, true))
            }
        };

        _customPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(0, 1, 0, 2),
            Items =
            {
                angRow,
                MakeCheckPairRow(_customLockScaleCheck, _customFree3DCheck),
                MakeThreeControlRow("S1 Scl", _customS1StartScale, _customS1MidScale, _customS1EndScale, labelWidth: 38),
                MakeThreeControlRow("S2 Scl", _customS2StartScale, _customS2MidScale, _customS2EndScale, labelWidth: 38),
                customButtonsRow
            }
        };
        stack.Items.Add(_customPanel);

        // Section divider: Explicit · Crown · Param
        stack.Items.Add(MakeSectionHeader("Explicit · Crown · Param"));

        // Explicit toggle + Fairing on a single row
        stack.Items.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_explicitControlCheck, false),
                    new TableCell(null, true),
                    new TableCell(MakeLeftLabel("Fairing", 40), false),
                    new TableCell(_fairingNum, false))
            }
        });

        // Explicit U/V Degree & Spans on a single compact row
        _explicitPanel.Content = new TableLayout
        {
            Spacing = new Size(3, 0),
            Padding = new Padding(2, 0, 0, 1),
            Rows =
            {
                new TableRow(
                    new TableCell(MakeBoldLabel("U", 12), false),
                    new TableCell(_uDegree, false),
                    new TableCell(MakeCenteredMutedLabel("/", 8), false),
                    new TableCell(_uSpans, false),
                    new TableCell(null, true),
                    new TableCell(MakeBoldLabel("V", 12), false),
                    new TableCell(_vDegree, false),
                    new TableCell(MakeCenteredMutedLabel("/", 8), false),
                    new TableCell(_vSpans, false))
            }
        };
        stack.Items.Add(_explicitPanel);

        // Crown Mode + Flip on a single row
        stack.Items.Add(new TableLayout
        {
            Spacing = new Size(5, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(MakeLeftLabel("Crown", 46), false),
                    new TableCell(_crownMode, true),
                    new TableCell(_flipCrown, false))
            }
        });

        _crownOptionsPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(8, 0, 0, 1),
            Items =
            {
                MakeSliderRow("Value", _crownValueSlider, _crownValueNum, labelWidth: 38),
                MakeSliderRow("Shape", _crownShapeSlider, _crownShapeNum, labelWidth: 38),
                MakeSliderRow("Pos", _crownPosSlider, _crownPosNum, labelWidth: 38)
            }
        };
        stack.Items.Add(_crownOptionsPanel);

        // Modify Parameter
        stack.Items.Add(_modifyParamCheck);
        _modifyParamPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(8, 0, 0, 1),
            Items =
            {
                MakeSliderRow("S1 Param", _param1Slider, _param1Num, labelWidth: 52),
                MakeSliderRow("S2 Param", _param2Slider, _param2Num, labelWidth: 52)
            }
        };
        stack.Items.Add(_modifyParamPanel);

        // Auto-only vertical scroll keeps 0px scrollbar for normal combinations while preventing
        // any clipping if Custom + Explicit + Crown + Modify Param are all expanded simultaneously.
        var scroll = new Scrollable
        {
            Content = stack,
            Border = BorderType.None,
            ExpandContentWidth = true
        };
        DisableHorizontalScrollBar(scroll);

        return new TabPage
        {
            Text = "Blend",
            Content = scroll
        };
    }

    private TabPage BuildFlowAndSurfaceTab()
    {
        _modifyRangePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(8, 0, 0, 2),
            Items =
            {
                MakeRangeRow("Side 1", _r1Start, _r1End),
                MakeRangeRow("Side 2", _r2Start, _r2End)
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
                MakeSectionHeader("Flow Control"),
                MakeLabeledRow("Start", _startFlow, labelWidth: 54),
                MakeLabeledRow("Interior", _interiorFlow, labelWidth: 54),
                MakeLabeledRow("End", _endFlow, labelWidth: 54),
                _modifyRangeCheck,
                _modifyRangePanel,
                MakeCheckPairRow(_flipSide1, _flipSide2),
                new Panel { Height = 2 },
                MakeSectionHeader("Surface Structure"),
                MakeLabeledRow("Type", _outputType, labelWidth: 54),
                MakeCheckPairRow(_bezierSurfacesCheck, _exactCvCheck),
                MakeLabeledRow("Short Tol", _shortEdgeTol, labelWidth: 54, stretchControl: false)
            }
        };

        var scroll = new Scrollable
        {
            Content = stack,
            Border = BorderType.None,
            ExpandContentWidth = true
        };
        DisableHorizontalScrollBar(scroll);

        return new TabPage
        {
            Text = "Flow & Surf",
            Content = scroll
        };
    }

    private TabPage BuildOptionsTab()
    {
        var tipLabel = new Label
        {
            Text = "Hold Ctrl while dragging for 0.15x fine-tune.",
            Font = DiagFont,
            TextColor = new Color(SystemColors.ControlText, 0.62f)
        };

        var stack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 5,
            Padding = new Padding(6, 6, 6, 6),
            Items =
            {
                MakeSectionHeader("Display & History"),
                MakeCheckPairRow(_showCvHullCheck, _continuityCheck),
                _createHistoryCheck,
                new Panel { Height = 2 },
                MakeSectionHeader("Evaluation"),
                MakeLabeledRow("G2 Metric", _g2Metric, labelWidth: 66),
                new Panel { Height = 2 },
                MakeSectionHeader("Interactive Drag"),
                MakeLabeledRow("Drag", _dragUpdate, labelWidth: 66),
                MakeSliderRow("Sensitivity", _dragSensSlider, _dragSensNum, labelWidth: 66),
                tipLabel
            }
        };

        var scroll = new Scrollable
        {
            Content = stack,
            Border = BorderType.None,
            ExpandContentWidth = true
        };
        DisableHorizontalScrollBar(scroll);

        return new TabPage
        {
            Text = "Options",
            Content = scroll
        };
    }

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
                            plugin.TryGetDialogLocation(out savedX, out savedY);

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

            // Clamp dialog size to logical screen work area (adapts automatically across 1080p/2K/4K & DPI).
            int maxW = System.Math.Max(308, (int)System.Math.Floor(workArea.Width * 0.45));
            int maxH = System.Math.Max(360, (int)System.Math.Floor(workArea.Height * 0.85));
            int targetW = System.Math.Min(BaseClientWidth, maxW);
            int targetH = System.Math.Min(BaseClientHeight, maxH);

            ClientSize = new Size(targetW, targetH);
            MinimumSize = ClientSize;

            // Approximate outer chrome height/width for safe screen clamping.
            int approxOuterW = targetW + 16;
            int approxOuterH = targetH + 38;

            int locX;
            int locY;
            if (hasSaved)
            {
                // Verify saved coordinates overlap at least one active monitor; otherwise recenter on owner screen.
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

    private void WireEvents()
    {
        _side1Cont.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _side2Cont.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _flipSide1Tan.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateTrimCheckboxAvailability();
            EmitChanged();
        };
        _flipSide2Tan.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateTrimCheckboxAvailability();
            EmitChanged();
        };
        _blendControl.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _lockShape.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_lockShape.Checked == true)
            {
                _suppressEvents = true;
                _shape2Num.Value = _shape1Num.Value;
                _shape2Slider.Value = _shape1Slider.Value;
                _suppressEvents = false;
            }
            EmitChanged();
        };

        BindSliderAndStepper(_shape1Slider, _shape1Num, 100.0, () =>
        {
            if (_lockShape.Checked == true)
            {
                _shape2Num.Value = _shape1Num.Value;
                _shape2Slider.Value = _shape1Slider.Value;
            }
        });

        BindSliderAndStepper(_shape2Slider, _shape2Num, 100.0, () =>
        {
            if (_lockShape.Checked == true)
            {
                _shape1Num.Value = _shape2Num.Value;
                _shape1Slider.Value = _shape2Slider.Value;
            }
        });

        BindSliderAndStepper(_unifiedFfSlider, _unifiedFfNum, 100.0, null);

        _customS1StartAng.ValueChanged += (_, _) => EmitChanged();
        _customS1EndAng.ValueChanged += (_, _) => EmitChanged();
        _customS2StartAng.ValueChanged += (_, _) => EmitChanged();
        _customS2EndAng.ValueChanged += (_, _) => EmitChanged();
        _customLockScaleCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            if (_customLockScaleCheck.Checked == true)
            {
                _suppressEvents = true;
                _customS2StartScale.Value = _customS1StartScale.Value;
                _customS2MidScale.Value = _customS1MidScale.Value;
                _customS2EndScale.Value = _customS1EndScale.Value;
                _suppressEvents = false;
            }
            EmitChanged();
        };

        void BindCustomScalePair(NumericStepper a, NumericStepper b)
        {
            a.ValueChanged += (_, _) =>
            {
                if (_suppressEvents) return;
                if (_customLockScaleCheck.Checked == true)
                {
                    _suppressEvents = true;
                    b.Value = a.Value;
                    _suppressEvents = false;
                }
                EmitChanged();
            };
            b.ValueChanged += (_, _) =>
            {
                if (_suppressEvents) return;
                if (_customLockScaleCheck.Checked == true)
                {
                    _suppressEvents = true;
                    a.Value = b.Value;
                    _suppressEvents = false;
                }
                EmitChanged();
            };
        }

        BindCustomScalePair(_customS1StartScale, _customS2StartScale);
        BindCustomScalePair(_customS1MidScale, _customS2MidScale);
        BindCustomScalePair(_customS1EndScale, _customS2EndScale);
        _customFree3DCheck.CheckedChanged += (_, _) => EmitChanged();
        _customSmoothBtn.Click += (_, _) => SmoothCvsRequested?.Invoke();
        _customResetBtn.Click += (_, _) =>
        {
            _suppressEvents = true;
            _customS1StartAng.Value = 0.0;
            _customS1EndAng.Value = 0.0;
            _customS2StartAng.Value = 0.0;
            _customS2EndAng.Value = 0.0;
            _customS1StartScale.Value = 1.0;
            _customS1MidScale.Value = 1.0;
            _customS1EndScale.Value = 1.0;
            _customS2StartScale.Value = 1.0;
            _customS2MidScale.Value = 1.0;
            _customS2EndScale.Value = 1.0;
            _definition.Parameters = _definition.Parameters with
            {
                CustomCvGridUCount = 0,
                CustomCvGridVCount = 0,
                CustomCvOffsets = null
            };
            _suppressEvents = false;
            EmitChanged();
        };

        _modifyParamCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        BindSliderAndStepper(_param1Slider, _param1Num, 100.0, UpdateTrimCheckboxAvailability);
        BindSliderAndStepper(_param2Slider, _param2Num, 100.0, UpdateTrimCheckboxAvailability);

        _crownMode.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            UpdateConditionalVisibility();
            SyncCrownSliderFromStepper();
            _suppressEvents = false;
            EmitChanged();
        };
        _crownValueSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double scale = GetCrownSliderScale();
            _crownValueNum.Value = System.Math.Clamp(_crownValueSlider.Value / scale, _crownValueNum.MinValue, _crownValueNum.MaxValue);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _crownValueSlider.MouseUp += (_, _) => CompleteSliderDrag();
        _crownValueNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            SyncCrownSliderFromStepper();
            _suppressEvents = false;
            EmitChanged();
        };
        _flipCrown.CheckedChanged += (_, _) => EmitChanged();
        BindSliderAndStepper(_crownShapeSlider, _crownShapeNum, 100.0, null);
        BindSliderAndStepper(_crownPosSlider, _crownPosNum, 100.0, null);

        _explicitControlCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _uDegree.ValueChanged += (_, _) => EmitChanged();
        _uSpans.ValueChanged += (_, _) => EmitChanged();
        _vDegree.ValueChanged += (_, _) => EmitChanged();
        _vSpans.ValueChanged += (_, _) => EmitChanged();
        _fairingNum.ValueChanged += (_, _) => EmitChanged();

        _startFlow.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            // Re-enabling a Flow Control mode on Start releases manual Start range override so it responds immediately.
            bool f1 = _flipSide1.Checked == true;
            bool f2 = _flipSide2.Checked == true;
            if (f1) _r1End.Value = 1.0; else _r1Start.Value = 0.0;
            if (f2) _r2End.Value = 1.0; else _r2Start.Value = 0.0;
            _definition.Parameters = _definition.Parameters with { RangeStartManual = false };
            _suppressEvents = false;
            EmitChanged();
        };
        _interiorFlow.SelectedIndexChanged += (_, _) => EmitChanged();
        _endFlow.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            bool f1 = _flipSide1.Checked == true;
            bool f2 = _flipSide2.Checked == true;
            if (f1) _r1Start.Value = 0.0; else _r1End.Value = 1.0;
            if (f2) _r2Start.Value = 0.0; else _r2End.Value = 1.0;
            _definition.Parameters = _definition.Parameters with { RangeEndManual = false };
            _suppressEvents = false;
            EmitChanged();
        };
        _modifyRangeCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        BindRangePair(_r1Start, _r1End, isSide1: true);
        BindRangePair(_r2Start, _r2End, isSide1: false);
        _flipSide1.CheckedChanged += (_, _) => EmitChanged();
        _flipSide2.CheckedChanged += (_, _) => EmitChanged();

        _outputType.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _bezierSurfacesCheck.CheckedChanged += (_, _) => EmitChanged();
        _exactCvCheck.CheckedChanged += (_, _) => EmitChanged();
        _shortEdgeTol.ValueChanged += (_, _) => EmitChanged();

        _createHistoryCheck.CheckedChanged += (_, _) => EmitChanged();
        _showCvHullCheck.CheckedChanged += (_, _) => EmitChanged();
        _continuityCheck.CheckedChanged += (_, _) => EmitChanged();
        _trimSide1.CheckedChanged += (_, _) => EmitChanged();
        _trimSide2.CheckedChanged += (_, _) => EmitChanged();
        _g2Metric.SelectedIndexChanged += (_, _) => EmitChanged();
        _dragUpdate.SelectedIndexChanged += (_, _) => EmitChanged();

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
                FreeformBlendPlugin.Instance?.SaveDialogLocation(loc.Value.X, loc.Value.Y);
        };

        // Rhino-style keyboard shortcuts: Esc cancels; Enter / Space commits; Ctrl+Z / Ctrl+Y undoes/redoes session params.
        // Never hijack keys consumed by focused NumericSteppers, Buttons, CheckBoxes, or open/focused DropDowns.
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
                // Let an open DropDown close its popup on Escape instead of cancelling the blend session.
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

        // Sensitivity never affects geometry: update directly without triggering any solve, clone, or viewport redraw.
        _dragSensSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double val = System.Math.Clamp(_dragSensSlider.Value, 0.0, 100.0);
            _dragSensNum.Value = val;
            _definition.DragSensitivity = val;
            _suppressEvents = false;
            SensitivityChanged?.Invoke(val);
        };
        _dragSensNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double val = System.Math.Clamp(_dragSensNum.Value, 0.0, 100.0);
            _dragSensSlider.Value = (int)System.Math.Round(val);
            _definition.DragSensitivity = val;
            _suppressEvents = false;
            SensitivityChanged?.Invoke(val);
        };

        _sliderSettleTimer.Elapsed += (_, _) =>
        {
            if (!_sliderDragActive)
            {
                _sliderSettleTimer.Stop();
                return;
            }

            // Wait while the user is still holding the left mouse button; commit the instant it is released.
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

    private void BindRangePair(NumericStepper startStepper, NumericStepper endStepper, bool isSide1)
    {
        const double minGap = 0.02;

        startStepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double start = System.Math.Clamp(startStepper.Value, startStepper.MinValue, startStepper.MaxValue);
            if (System.Math.Abs(startStepper.Value - start) > 1e-12)
                startStepper.Value = start;
            if (endStepper.Value < start + minGap - 1e-9)
                endStepper.Value = System.Math.Min(endStepper.MaxValue, System.Math.Round(start + minGap, 2));
            bool flipped = isSide1 ? (_flipSide1.Checked == true) : (_flipSide2.Checked == true);
            _definition.Parameters = flipped
                ? _definition.Parameters with { RangeEndManual = true }
                : _definition.Parameters with { RangeStartManual = true };
            _suppressEvents = false;
            EmitChanged();
        };

        endStepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double end = System.Math.Clamp(endStepper.Value, endStepper.MinValue, endStepper.MaxValue);
            if (System.Math.Abs(endStepper.Value - end) > 1e-12)
                endStepper.Value = end;
            if (startStepper.Value > end - minGap + 1e-9)
                startStepper.Value = System.Math.Max(startStepper.MinValue, System.Math.Round(end - minGap, 2));
            bool flipped = isSide1 ? (_flipSide1.Checked == true) : (_flipSide2.Checked == true);
            _definition.Parameters = flipped
                ? _definition.Parameters with { RangeStartManual = true }
                : _definition.Parameters with { RangeEndManual = true };
            _suppressEvents = false;
            EmitChanged();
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

    public void SyncFromDefinition(BlendDefinition def)
    {
        _suppressEvents = true;
        _definition = def.Clone();
        var p = _definition.Parameters;

        bool side1HasSurface = _preSelectionMode
            || (def.Side1Segments.Exists(s => s.HasSupportSurface) && (_side1HasSurfaceFromOutput ?? true));
        bool side2HasSurface = _preSelectionMode
            || (def.Side2Segments.Exists(s => s.HasSupportSurface) && (_side2HasSurfaceFromOutput ?? true));
        _side1Cont.SelectedIndex = side1HasSurface ? (int)p.Side1Continuity : (int)ContinuityOrder.G0;
        _side2Cont.SelectedIndex = side2HasSurface ? (int)p.Side2Continuity : (int)ContinuityOrder.G0;
        _flipSide1Tan.Checked = side1HasSurface && p.FlipSide1Tangent;
        _flipSide2Tan.Checked = side2HasSurface && p.FlipSide2Tangent;
        ApplySideContinuityAvailability(side1HasSurface, side2HasSurface);

        _blendControl.SelectedIndex = (int)p.BlendControl;

        _lockShape.Checked = p.SymmetricFormFactor;
        _shape1Num.Value = System.Math.Clamp(p.FormFactor1, _shape1Num.MinValue, _shape1Num.MaxValue);
        _shape1Slider.Value = (int)System.Math.Clamp(System.Math.Round(p.FormFactor1 * 100.0), _shape1Slider.MinValue, _shape1Slider.MaxValue);
        _shape2Num.Value = System.Math.Clamp(p.FormFactor2, _shape2Num.MinValue, _shape2Num.MaxValue);
        _shape2Slider.Value = (int)System.Math.Clamp(System.Math.Round(p.FormFactor2 * 100.0), _shape2Slider.MinValue, _shape2Slider.MaxValue);

        _unifiedFfNum.Value = System.Math.Clamp(p.UnifiedFormFactor, _unifiedFfNum.MinValue, _unifiedFfNum.MaxValue);
        _unifiedFfSlider.Value = (int)System.Math.Clamp(System.Math.Round(p.UnifiedFormFactor * 100.0), _unifiedFfSlider.MinValue, _unifiedFfSlider.MaxValue);

        _customS1StartAng.Value = System.Math.Clamp(p.CustomSide1StartAngleDeg, -75.0, 75.0);
        _customS1EndAng.Value = System.Math.Clamp(p.CustomSide1EndAngleDeg, -75.0, 75.0);
        _customS2StartAng.Value = System.Math.Clamp(p.CustomSide2StartAngleDeg, -75.0, 75.0);
        _customS2EndAng.Value = System.Math.Clamp(p.CustomSide2EndAngleDeg, -75.0, 75.0);
        _customS1StartScale.Value = System.Math.Clamp(p.CustomSide1StartScale, 0.15, 3.00);
        _customS1MidScale.Value = System.Math.Clamp(p.CustomSide1MidScale, 0.15, 3.00);
        _customS1EndScale.Value = System.Math.Clamp(p.CustomSide1EndScale, 0.15, 3.00);
        _customS2StartScale.Value = System.Math.Clamp(p.CustomSide2StartScale, 0.15, 3.00);
        _customS2MidScale.Value = System.Math.Clamp(p.CustomSide2MidScale, 0.15, 3.00);
        _customS2EndScale.Value = System.Math.Clamp(p.CustomSide2EndScale, 0.15, 3.00);
        _customLockScaleCheck.Checked = p.CustomLockSideScales;
        _customFree3DCheck.Checked = p.CustomFree3DCvDrag;

        _modifyParamCheck.Checked = p.ModifyParameter;
        _param1Num.Value = System.Math.Clamp(p.Side1Parameter, _param1Num.MinValue, _param1Num.MaxValue);
        _param1Slider.Value = (int)System.Math.Clamp(System.Math.Round(p.Side1Parameter * 100.0), _param1Slider.MinValue, _param1Slider.MaxValue);
        _param2Num.Value = System.Math.Clamp(p.Side2Parameter, _param2Num.MinValue, _param2Num.MaxValue);
        _param2Slider.Value = (int)System.Math.Clamp(System.Math.Round(p.Side2Parameter * 100.0), _param2Slider.MinValue, _param2Slider.MaxValue);

        _crownMode.SelectedIndex = (int)p.CrownMode;
        UpdateCrownValueRangeAndClamp();
        _crownValueNum.Value = System.Math.Clamp(p.Crown, _crownValueNum.MinValue, _crownValueNum.MaxValue);
        SyncCrownSliderFromStepper();
        _flipCrown.Checked = p.FlipCrown;
        _crownShapeNum.Value = System.Math.Clamp(p.CrownShape, _crownShapeNum.MinValue, _crownShapeNum.MaxValue);
        _crownShapeSlider.Value = (int)System.Math.Clamp(System.Math.Round(_crownShapeNum.Value * 100.0), _crownShapeSlider.MinValue, _crownShapeSlider.MaxValue);
        _crownPosNum.Value = System.Math.Clamp(p.CrownPosition, _crownPosNum.MinValue, _crownPosNum.MaxValue);
        _crownPosSlider.Value = (int)System.Math.Clamp(System.Math.Round(_crownPosNum.Value * 100.0), _crownPosSlider.MinValue, _crownPosSlider.MaxValue);

        _explicitControlCheck.Checked = p.ExplicitControl;
        _uDegree.Value = System.Math.Clamp(p.UDegree, 1, 9);
        _uSpans.Value = System.Math.Clamp(p.USpans, 1, FreeformBlend.Core.Solver.SingleSpanBlendSolver.MaxExplicitSpans);
        _vDegree.Value = System.Math.Clamp(p.VDegree, 1, 9);
        _vSpans.Value = System.Math.Clamp(p.VSpans, 1, FreeformBlend.Core.Solver.SingleSpanBlendSolver.MaxExplicitSpans);
        _fairingNum.Value = System.Math.Clamp(p.FairingWeight, _fairingNum.MinValue, _fairingNum.MaxValue);

        _startFlow.SelectedIndex = FlowEnumToIndex(p.StartAlign);
        _interiorFlow.SelectedIndex = (int)p.InteriorFlow;
        _endFlow.SelectedIndex = FlowEnumToIndex(p.EndAlign);
        _modifyRangeCheck.Checked = p.ModifyRange;
        _r1Start.Value = p.Side1RangeStart;
        _r1End.Value = p.Side1RangeEnd;
        _r2Start.Value = p.Side2RangeStart;
        _r2End.Value = p.Side2RangeEnd;
        _flipSide1.Checked = p.FlipSide1Direction;
        _flipSide2.Checked = p.FlipSide2Direction;

        _outputType.SelectedIndex = (int)p.OutputType;
        _bezierSurfacesCheck.Checked = p.BezierSurfaces;
        _exactCvCheck.Checked = p.UseExactCvToCv;
        _shortEdgeTol.Value = System.Math.Clamp(p.ShortEdgeTolerance, _shortEdgeTol.MinValue, _shortEdgeTol.MaxValue);

        _createHistoryCheck.Checked = _definition.AutoUpdateHistory;
        _showCvHullCheck.Checked = _definition.ShowControlPolygon;
        _continuityCheck.Checked = _definition.ShowContinuityLabels;
        _trimSide1.Checked = _definition.TrimSide1;
        _trimSide2.Checked = _definition.TrimSide2;
        _g2Metric.SelectedIndex = (int)_definition.G2Metric;
        _dragUpdate.SelectedIndex = (int)_definition.DragUpdate;
        double sens = System.Math.Clamp(_definition.DragSensitivity, _dragSensNum.MinValue, _dragSensNum.MaxValue);
        _dragSensNum.Value = System.Math.Round(sens);
        _dragSensSlider.Value = (int)System.Math.Clamp(System.Math.Round(sens), _dragSensSlider.MinValue, _dragSensSlider.MaxValue);

        UpdateConditionalVisibility();
        _suppressEvents = false;
    }

    private double GetCrownSliderScale() =>
        _crownMode.SelectedIndex == (int)CrownMode.Absolute ? 5.0 : 500.0;

    private void UpdateCrownValueRangeAndClamp()
    {
        var mode = (CrownMode)System.Math.Max(0, _crownMode.SelectedIndex);
        bool isProportional = mode == CrownMode.Proportional;
        bool isAbsolute = mode == CrownMode.Absolute;

        double maxValue = isProportional ? 0.50 : 50.00;
        _crownValueNum.MaxValue = maxValue;
        _crownValueNum.Increment = isAbsolute ? 0.5 : 0.02;

        double clamped = System.Math.Clamp(_crownValueNum.Value, _crownValueNum.MinValue, maxValue);
        if (System.Math.Abs(_crownValueNum.Value - clamped) > 1e-12)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            _crownValueNum.Value = clamped;
            _suppressEvents = prev;
        }
    }

    private void SyncCrownSliderFromStepper()
    {
        double scale = GetCrownSliderScale();
        _crownValueSlider.Value = (int)System.Math.Clamp(
            System.Math.Round(_crownValueNum.Value * scale),
            _crownValueSlider.MinValue,
            _crownValueSlider.MaxValue);
    }

    private void ApplySideContinuityAvailability(bool side1HasSurface, bool side2HasSurface)
    {
        const string freeCurveTip = "Free curve boundary (no parent surface) supports G0 Position only.";

        _side1Cont.Enabled = side1HasSurface;
        _side1Cont.ToolTip = side1HasSurface ? string.Empty : freeCurveTip;
        if (!side1HasSurface && _side1Cont.SelectedIndex != (int)ContinuityOrder.G0)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            _side1Cont.SelectedIndex = (int)ContinuityOrder.G0;
            _suppressEvents = prev;
        }

        _side2Cont.Enabled = side2HasSurface;
        _side2Cont.ToolTip = side2HasSurface ? string.Empty : freeCurveTip;
        if (!side2HasSurface && _side2Cont.SelectedIndex != (int)ContinuityOrder.G0)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            _side2Cont.SelectedIndex = (int)ContinuityOrder.G0;
            _suppressEvents = prev;
        }

        _flipSide1Tan.Enabled = side1HasSurface && _side1Cont.SelectedIndex >= (int)ContinuityOrder.G1;
        _flipSide2Tan.Enabled = side2HasSurface && _side2Cont.SelectedIndex >= (int)ContinuityOrder.G1;
    }

    private static bool HasAnySurface(EdgeBoundaryInput input)
    {
        foreach (var s in input.Samples)
        {
            if (s.HasSurface)
                return true;
        }
        return false;
    }

    private void UpdateConditionalVisibility()
    {
        bool isShape = _blendControl.SelectedIndex == (int)BlendControlMode.Shape;
        bool isCustom = _blendControl.SelectedIndex == (int)BlendControlMode.Custom;
        _shapePanel.Visible = isShape;
        _formFactorPanel.Visible = !isShape;
        _customPanel.Visible = isCustom;

        _modifyParamPanel.Visible = _modifyParamCheck.Enabled && _modifyParamCheck.Checked == true;

        bool crownOn = _crownMode.SelectedIndex != (int)CrownMode.Off;
        _flipCrown.Enabled = crownOn;
        _crownOptionsPanel.Visible = crownOn;
        UpdateCrownValueRangeAndClamp();

        bool explicitOn = _explicitControlCheck.Checked == true;
        _explicitPanel.Visible = explicitOn;
        _fairingNum.Enabled = explicitOn;

        bool isMultiple = _outputType.SelectedIndex == (int)BlendOutputType.MultipleSurfaces;
        _interiorFlow.Enabled = isMultiple;
        _bezierSurfacesCheck.Enabled = isMultiple;
        _uSpans.Enabled = true;
        _vSpans.Enabled = true;

        _modifyRangePanel.Visible = _modifyRangeCheck.Checked == true;
        _flipSide1Tan.Enabled = _side1Cont.Enabled && _side1Cont.SelectedIndex >= (int)ContinuityOrder.G1;
        _flipSide2Tan.Enabled = _side2Cont.Enabled && _side2Cont.SelectedIndex >= (int)ContinuityOrder.G1;
        UpdateTrimCheckboxAvailability();
    }

    private void UpdateTrimCheckboxAvailability()
    {
        bool side1HasCos = _definition.Side1Segments.Exists(s => s.IsCurveOnSurface);
        bool side2HasCos = _definition.Side2Segments.Exists(s => s.IsCurveOnSurface);
        bool modParamOn = _modifyParamCheck.Enabled && _modifyParamCheck.Checked == true;

        bool canTrim1 = side1HasCos
            || (modParamOn && _param1Num.Enabled && _param1Num.Value > 1e-5 && _flipSide1Tan.Checked != true);
        bool canTrim2 = side2HasCos
            || (modParamOn && _param2Num.Enabled && _param2Num.Value > 1e-5 && _flipSide2Tan.Checked != true);

        _trimSide1.Enabled = canTrim1;
        _trimSide2.Enabled = canTrim2;

        if (!canTrim1 && _trimSide1.Checked == true)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            try { _trimSide1.Checked = false; }
            finally { _suppressEvents = prev; }
        }
        if (!canTrim2 && _trimSide2.Checked == true)
        {
            bool prev = _suppressEvents;
            _suppressEvents = true;
            try { _trimSide2.Checked = false; }
            finally { _suppressEvents = prev; }
        }
    }

    public void UpdateUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    public void UpdateCvStatus(string? statusText)
    {
        string next = statusText ?? string.Empty;
        if (_cvStatusLabel.Text != next)
            _cvStatusLabel.Text = next;
    }

    public void UpdateDiagnostics(RhinoBlendOutput? output, string? error)
    {
        if (output is null)
        {
            bool defS1HasSurface = _definition.Side1Segments.Exists(s => s.HasSupportSurface);
            bool defS2HasSurface = _definition.Side2Segments.Exists(s => s.HasSupportSurface);
            ApplySideContinuityAvailability(defS1HasSurface, defS2HasSurface);
            _spanStatusLabel.Text = "Solve failed";
            _diagnosticsLabel.Text = error ?? "Unable to solve blend.";
            return;
        }

        bool side1HasSurface = HasAnySurface(output.Side1Input);
        bool side2HasSurface = HasAnySurface(output.Side2Input);
        _side1HasSurfaceFromOutput = side1HasSurface;
        _side2HasSurfaceFromOutput = side2HasSurface;
        ApplySideContinuityAvailability(side1HasSurface, side2HasSurface);

        // Modify Parameter requires at least one untrimmed isoparametric surface boundary.
        bool canParam1 = output.ParamSlideCurve1 is not null;
        bool canParam2 = output.ParamSlideCurve2 is not null;
        bool canModifyParam = canParam1 || canParam2;
        _modifyParamCheck.Enabled = canModifyParam;
        _param1Slider.Enabled = canParam1;
        _param1Num.Enabled = canParam1;
        _param2Slider.Enabled = canParam2;
        _param2Num.Enabled = canParam2;
        _modifyParamPanel.Visible = canModifyParam && _modifyParamCheck.Checked == true;
        UpdateTrimCheckboxAvailability();

        var r = output.SolveResult;
        bool isMultiPatch = r.PatchSurfaces is { Count: > 1 };
        _customFree3DCheck.Enabled = !isMultiPatch;
        _customSmoothBtn.Enabled = !isMultiPatch;
        string cvTip = isMultiPatch ? "Direct CV drag & Smooth CVs are available in Single Surface mode only." : "Free 3D CV Drag (Unlock G1/G2 constraints)";
        _customFree3DCheck.ToolTip = cvTip;
        _customSmoothBtn.ToolTip = isMultiPatch ? cvTip : "Smooth internal CVs";

        if (r.PatchSurfaces is { Count: > 1 } multiPatches)
        {
            bool allBezier = true;
            foreach (var patch in multiPatches)
            {
                if (!patch.IsSingleSpan)
                {
                    allBezier = false;
                    break;
                }
            }

            if (allBezier)
            {
                _spanStatusLabel.Text = $"Multiple ({multiPatches.Count} Bezier) {r.EffectiveUDegree}x{r.EffectiveVDegree}";
            }
            else
            {
                int totalUSpans = 0;
                foreach (var patch in multiPatches)
                    totalUSpans += patch.USpans;
                _spanStatusLabel.Text = $"Multiple ({multiPatches.Count} Multi-Span, {totalUSpans} U-spans) {r.EffectiveUDegree}x{r.EffectiveVDegree}";
            }
        }
        else
        {
            string spanKind = r.Surface.IsSingleSpan ? "Single-Span" : $"Multi ({r.EffectiveUSpans}x{r.EffectiveVSpans})";
            string exactTag = (r.UsedExactCvSide1, r.UsedExactCvSide2) switch
            {
                (true, true) => "Exact CV | ",
                (true, false) => "Exact S1 | ",
                (false, true) => "Exact S2 | ",
                _ => ""
            };
            _spanStatusLabel.Text = $"{exactTag}{spanKind} {r.EffectiveUDegree}x{r.EffectiveVDegree} ({r.Surface.UCount}x{r.Surface.VCount} CVs)";
        }

        var m1 = r.Side1Metrics;
        var m2 = r.Side2Metrics;
        string g3s1 = _definition.Parameters.Side1Continuity == ContinuityOrder.G3 ? $" | G3 {m1.MaxCurvatureRateError:F3}" : "";
        string g3s2 = _definition.Parameters.Side2Continuity == ContinuityOrder.G3 ? $" | G3 {m2.MaxCurvatureRateError:F3}" : "";

        string g2s1 = _definition.G2Metric == G2MetricMode.AliasNormalized
            ? $"{m1.MaxCurvatureAliasError:F3}"
            : $"{m1.MaxCurvatureRelativeError * 100.0:F1}%";
        string g2s2 = _definition.G2Metric == G2MetricMode.AliasNormalized
            ? $"{m2.MaxCurvatureAliasError:F3}"
            : $"{m2.MaxCurvatureRelativeError * 100.0:F1}%";

        string interLine = "";
        if (r.InterPatchMetrics is { } im)
        {
            string g2i = _definition.G2Metric == G2MetricMode.AliasNormalized
                ? $"{im.MaxCurvatureAliasError:F3}"
                : $"{im.MaxCurvatureRelativeError * 100.0:F1}%";
            interLine = $"\nSeam: G0 {im.MaxPositionError:F3} | G1 {im.MaxTangentAngleDeg:F2}° | G2 {g2i}";
        }

        string s1Line = side1HasSurface
            ? $"S1: G0 {m1.MaxPositionError:F3} | G1 {m1.MaxTangentAngleDeg:F2}° | G2 {g2s1}{g3s1}"
            : $"S1: G0 {m1.MaxPositionError:F3} (Free Curve)";
        string s2Line = side2HasSurface
            ? $"S2: G0 {m2.MaxPositionError:F3} | G1 {m2.MaxTangentAngleDeg:F2}° | G2 {g2s2}{g3s2}"
            : $"S2: G0 {m2.MaxPositionError:F3} (Free Curve)";

        _diagnosticsLabel.Text = $"{s1Line}\n{s2Line}{interLine}";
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
        double r1s = System.Math.Clamp(_r1Start.Value, 0.0, 0.98);
        double r1e = System.Math.Clamp(System.Math.Max(_r1End.Value, r1s + 0.02), 0.02, 1.0);
        double r2s = System.Math.Clamp(_r2Start.Value, 0.0, 0.98);
        double r2e = System.Math.Clamp(System.Math.Max(_r2End.Value, r2s + 0.02), 0.02, 1.0);

        bool lockShape = _lockShape.Checked == true;
        double s1 = _shape1Num.Value;
        double s2 = lockShape ? s1 : _shape2Num.Value;

        _definition.AutoUpdate = true;
        _definition.AutoUpdateHistory = _createHistoryCheck.Checked == true;
        _definition.ShowControlPolygon = _showCvHullCheck.Checked == true;
        _definition.ShowContinuityLabels = _continuityCheck.Checked == true;
        _definition.TrimSide1 = _trimSide1.Enabled && _trimSide1.Checked == true;
        _definition.TrimSide2 = _trimSide2.Enabled && _trimSide2.Checked == true;
        _definition.G2Metric = (G2MetricMode)System.Math.Max(0, _g2Metric.SelectedIndex);
        _definition.DragUpdate = (DragUpdateMode)System.Math.Max(0, _dragUpdate.SelectedIndex);
        _definition.DragSensitivity = System.Math.Clamp(_dragSensNum.Value, 0.0, 100.0);

        _definition.Parameters = _definition.Parameters with
        {
            Side1Continuity = _side1Cont.Enabled ? (ContinuityOrder)System.Math.Max(0, _side1Cont.SelectedIndex) : ContinuityOrder.G0,
            Side2Continuity = _side2Cont.Enabled ? (ContinuityOrder)System.Math.Max(0, _side2Cont.SelectedIndex) : ContinuityOrder.G0,
            BlendControl = (BlendControlMode)System.Math.Max(0, _blendControl.SelectedIndex),
            SymmetricFormFactor = lockShape,
            FormFactor1 = s1,
            FormFactor2 = s2,
            UnifiedFormFactor = _unifiedFfNum.Value,
            CustomSide1StartAngleDeg = _customS1StartAng.Value,
            CustomSide1EndAngleDeg = _customS1EndAng.Value,
            CustomSide2StartAngleDeg = _customS2StartAng.Value,
            CustomSide2EndAngleDeg = _customS2EndAng.Value,
            CustomSide1StartScale = _customS1StartScale.Value,
            CustomSide1MidScale = _customS1MidScale.Value,
            CustomSide1EndScale = _customS1EndScale.Value,
            CustomSide2StartScale = _customS2StartScale.Value,
            CustomSide2MidScale = _customS2MidScale.Value,
            CustomSide2EndScale = _customS2EndScale.Value,
            CustomLockSideScales = _customLockScaleCheck.Checked == true,
            CustomFree3DCvDrag = _customFree3DCheck.Checked == true,
            ModifyParameter = _modifyParamCheck.Checked == true,
            Side1Parameter = _param1Num.Value,
            Side2Parameter = _param2Num.Value,
            CrownMode = (CrownMode)System.Math.Max(0, _crownMode.SelectedIndex),
            Crown = _crownValueNum.Value,
            FlipCrown = _flipCrown.Checked == true,
            CrownShape = _crownShapeNum.Value,
            CrownPosition = _crownPosNum.Value,
            ExplicitControl = _explicitControlCheck.Checked == true,
            SurfaceStructure = ((int)_uSpans.Value > 1 || (int)_vSpans.Value > 1)
                ? BlendSurfaceStructure.ExplicitMultiSpan
                : BlendSurfaceStructure.SingleSpanBezier,
            OutputType = (BlendOutputType)System.Math.Max(0, _outputType.SelectedIndex),
            BezierSurfaces = _bezierSurfacesCheck.Checked == true,
            UseExactCvToCv = _exactCvCheck.Checked == true,
            UDegree = (int)_uDegree.Value,
            USpans = (int)_uSpans.Value,
            VDegree = (int)_vDegree.Value,
            VSpans = (int)_vSpans.Value,
            FairingWeight = _fairingNum.Value,
            ShortEdgeTolerance = _shortEdgeTol.Value,
            StartAlign = FlowIndexToEnum(_startFlow.SelectedIndex),
            InteriorFlow = (InteriorFlowMode)System.Math.Max(0, _interiorFlow.SelectedIndex),
            EndAlign = FlowIndexToEnum(_endFlow.SelectedIndex),
            ModifyRange = _modifyRangeCheck.Checked == true,
            Side1RangeStart = r1s,
            Side1RangeEnd = r1e,
            Side2RangeStart = r2s,
            Side2RangeEnd = r2e,
            FlipSide1Direction = _flipSide1.Checked == true,
            FlipSide2Direction = _flipSide2.Checked == true,
            FlipSide1Tangent = _flipSide1Tan.Enabled && _flipSide1Tan.Checked == true,
            FlipSide2Tangent = _flipSide2Tan.Enabled && _flipSide2Tan.Checked == true
        };
    }

    private bool IsAnyNumericStepperFocused() =>
        _shape1Num.HasFocus || _shape2Num.HasFocus || _unifiedFfNum.HasFocus ||
        _customS1StartAng.HasFocus || _customS1EndAng.HasFocus || _customS2StartAng.HasFocus || _customS2EndAng.HasFocus ||
        _customS1StartScale.HasFocus || _customS1MidScale.HasFocus || _customS1EndScale.HasFocus ||
        _customS2StartScale.HasFocus || _customS2MidScale.HasFocus || _customS2EndScale.HasFocus ||
        _param1Num.HasFocus || _param2Num.HasFocus ||
        _crownValueNum.HasFocus || _crownShapeNum.HasFocus || _crownPosNum.HasFocus ||
        _uDegree.HasFocus || _uSpans.HasFocus || _vDegree.HasFocus || _vSpans.HasFocus ||
        _fairingNum.HasFocus || _r1Start.HasFocus || _r1End.HasFocus || _r2Start.HasFocus || _r2End.HasFocus ||
        _shortEdgeTol.HasFocus || _dragSensNum.HasFocus;

    private bool IsSpaceConsumingControlFocused() =>
        _flipSide1Tan.HasFocus || _flipSide2Tan.HasFocus ||
        _lockShape.HasFocus || _customLockScaleCheck.HasFocus || _customFree3DCheck.HasFocus || _modifyParamCheck.HasFocus ||
        _flipCrown.HasFocus || _explicitControlCheck.HasFocus || _modifyRangeCheck.HasFocus ||
        _flipSide1.HasFocus || _flipSide2.HasFocus || _bezierSurfacesCheck.HasFocus ||
        _exactCvCheck.HasFocus || _createHistoryCheck.HasFocus || _showCvHullCheck.HasFocus ||
        _continuityCheck.HasFocus;

    private bool IsAnyButtonFocused() =>
        _customSmoothBtn.HasFocus || _customResetBtn.HasFocus ||
        _undoBtn.HasFocus || _redoBtn.HasFocus ||
        _defaultsBtn.HasFocus || _cancelBtn.HasFocus || _applyBtn.HasFocus;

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

        // On Windows Rhino 9 (Eto.Wpf), enable track click-to-jump and hide dense tick marks for smooth dragging.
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

    // --- Compact single-line row builders ---

    private static Panel MakeDivider() => new()
    {
        Height = 1,
        BackgroundColor = new Color(SystemColors.ControlText, 0.18f)
    };

    private static Control MakeSectionHeader(string title) => new TableLayout
    {
        Spacing = new Size(5, 0),
        Padding = new Padding(0, 2, 0, 1),
        Rows =
        {
            new TableRow(
                new TableCell(new Label
                {
                    Text = title,
                    Font = SectionFont,
                    TextColor = new Color(SystemColors.ControlText, 0.72f),
                    VerticalAlignment = VerticalAlignment.Center
                }, false),
                new TableCell(new StackLayout
                {
                    Orientation = Orientation.Vertical,
                    HorizontalContentAlignment = HorizontalAlignment.Stretch,
                    Padding = new Padding(0, 6, 0, 0),
                    Items = { MakeDivider() }
                }, true))
        }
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

    private static Label MakeBoldLabel(string text, int width) => new()
    {
        Text = text,
        Font = UiBoldFont,
        Width = width,
        Wrap = WrapMode.None,
        TextAlignment = TextAlignment.Left,
        VerticalAlignment = VerticalAlignment.Center
    };

    private static Label MakeCenteredMutedLabel(string text, int width) => new()
    {
        Text = text,
        Font = UiFont,
        Width = width,
        Wrap = WrapMode.None,
        TextColor = new Color(SystemColors.ControlText, 0.55f),
        TextAlignment = TextAlignment.Center,
        VerticalAlignment = VerticalAlignment.Center
    };

    private static Control MakeLabeledRow(string labelText, Control control, int labelWidth, bool stretchControl = true) => new TableLayout
    {
        Spacing = new Size(4, 0),
        Rows =
        {
            stretchControl
                ? new TableRow(new TableCell(MakeLeftLabel(labelText, labelWidth), false), new TableCell(control, true))
                : new TableRow(new TableCell(MakeLeftLabel(labelText, labelWidth), false), new TableCell(control, false), new TableCell(null, true))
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

    private static Control MakeRangeRow(string labelText, Control startCtrl, Control endCtrl) => new TableLayout
    {
        Spacing = new Size(4, 0),
        Rows =
        {
            new TableRow(
                new TableCell(MakeLeftLabel(labelText, 46), false),
                new TableCell(startCtrl, false),
                new TableCell(MakeCenteredMutedLabel("–", 10), false),
                new TableCell(endCtrl, false),
                new TableCell(null, true))
        }
    };

    private static Control MakeCheckPairRow(CheckBox left, CheckBox right) => new TableLayout
    {
        Spacing = new Size(6, 0),
        Rows =
        {
            new TableRow(
                new TableCell(left, true),
                new TableCell(right, true))
        }
    };

    private static Control MakeThreeControlRow(string labelText, Control c1, Control c2, Control c3, int labelWidth) => new TableLayout
    {
        Spacing = new Size(3, 0),
        Rows =
        {
            new TableRow(
                new TableCell(MakeLeftLabel(labelText, labelWidth), false),
                new TableCell(c1, true),
                new TableCell(c2, true),
                new TableCell(c3, true))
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

    private static DropDown CreateBlendControlDropDown() =>
        CreateCompactDropDown("Shape", "Form Factor", "Custom (VSR)");

    private static DropDown CreateCrownModeDropDown() =>
        CreateCompactDropDown("Off", "Proportional", "Absolute");

    private static DropDown CreateFlowControlDropDown() =>
        CreateCompactDropDown("Default (Iso)", "Perpendicular (90°)", "Edge Align", "Connect", "Extend");

    private static DropDown CreateInteriorFlowDropDown() =>
        CreateCompactDropDown("Free", "Default (Iso)", "Perpendicular (90°)", "Edge Align", "Connect");

    private static DropDown CreateOutputTypeDropDown() =>
        CreateCompactDropDown("Single Surface", "Multiple Surfaces");

    private static DropDown CreateG2MetricDropDown() =>
        CreateCompactDropDown("Alias (0-1)", "Percent (%)");

    private static DropDown CreateDragUpdateDropDown() =>
        CreateCompactDropDown("Live", "Wireframe on Drag", "On Release");

    private static int FlowEnumToIndex(EdgeAlignMode mode) => mode switch
    {
        EdgeAlignMode.Default => 0,
        EdgeAlignMode.Perpendicular => 1,
        EdgeAlignMode.Edge => 2,
        EdgeAlignMode.ConnectEnds => 3,
        EdgeAlignMode.Extend => 4,
        _ => 0
    };

    private static EdgeAlignMode FlowIndexToEnum(int index) => index switch
    {
        1 => EdgeAlignMode.Perpendicular,
        2 => EdgeAlignMode.Edge,
        3 => EdgeAlignMode.ConnectEnds,
        4 => EdgeAlignMode.Extend,
        _ => EdgeAlignMode.Default
    };
}
