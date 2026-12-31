using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Rail;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Modeless Alias 2026-style Rail Control Window built on <see cref="AliasControlFormBase"/>
/// and <see cref="ControlWindowPrimitives"/>.
/// Hosts Generation/Rail count selectors (editable during PreSelection), dynamic Continuity/Collinear/Rebuild table,
/// Mono-Rail / Bi-Rail conditional sweep controls, 2-Gen Blend Control, Explicit/Auto Surface Structure,
/// Control Options, live diagnostics, and 500ms keyboard-debounced NumericStepper input.
/// </summary>
public sealed class FreeformRailDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 348;
    private const int BaseClientHeight = 560;

    // Shared Continuity Table column widths guaranteeing exact header-to-row alignment.
    private const int ColEdgeWidth = 44;
    private const int ColContWidth = 68;
    private const int ColCollinearWidth = 54;
    private const int ColRebuildWidth = 48;
    private const int ColStatusWidth = 44;

    private static readonly string[] SlotRowTitles = ["Gen 1", "Gen 2", "Rail 1", "Rail 2"];

    private sealed class BoundaryRowControls
    {
        public required Panel RowContainer { get; init; }
        public required Label BoundaryLabel { get; init; }
        public required DropDown ContinuityDrop { get; init; }
        public required CheckBox CollinearCheck { get; init; }
        public required CheckBox RebuildCheck { get; init; }
        public required Label StatusBadge { get; init; }
    }

    private sealed class BoundaryDiagRow
    {
        public required Panel RowContainer { get; init; }
        public required Label EdgeLabel { get; init; }
        public required Label MetricsLabel { get; init; }
        public required Label ResultLabel { get; init; }
    }

    private readonly BoundaryRowControls[] _rows = new BoundaryRowControls[4];
    private readonly BoundaryDiagRow[] _diagRows = new BoundaryDiagRow[4];
    private readonly BoundaryDiagRow _interiorDiagRow;
    private readonly Panel _boundaryDiagPanel = new();
    private readonly bool[] _slotHasSurface = new bool[4];
    private readonly SliderSettleGuard _sliderSettleGuard;
    private readonly UITimer _stepperCommitTimer;

    private RailDefinition _definition;
    private bool _suppressEvents;
    private bool _preSelectionMode;
    private bool _stepperTypingActive;
    private bool _pendingStepperCommit;

    public bool IsPreSelectionMode => _preSelectionMode;

    // Curve counts
    private readonly DropDown _genCountDrop = ControlWindowPrimitives.CreateCompactDropDown("1", "2", "2+");
    private readonly DropDown _railCountDrop = ControlWindowPrimitives.CreateCompactDropDown("1 (Mono-Rail)", "2 (Bi-Rail)");

    // 2+ Multi-Gen options
    private readonly Panel _multiGenPanel = new();
    private readonly CheckBox _rebuildInteriorGensCheck = ControlWindowPrimitives.CreateCheckBox(
        "Rebuild Interior Gen. Curves",
        "Reparameterize interior generation curves by uniform arc-length in 2+ multi-gen mode");

    // Curve Segments (1-Gen partial arc-length range controls)
    private readonly Panel _curveSegmentsSectionPanel = new();
    private readonly CheckBox _curveSegmentsCheck = ControlWindowPrimitives.CreateCheckBox(
        "Curve Segments",
        "Restrict 1-Gen Rail (and Mono-Rail Gen 1) to partial [Start..End] arc-length ranges with draggable viewport arrows");
    private readonly Panel _curveSegmentsPanel = new();
    private readonly Panel _rail2RangePanel = new();
    private readonly Panel _gen1RangePanel = new();
    private readonly Slider _rail1StartSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 980, 100);
    private readonly NumericStepper _rail1StartNum = ControlWindowPrimitives.CreateStepper(0.00, 0.98, 0.01, 2, 54, "Rail 1 start arc-length fraction [0.00..0.98]");
    private readonly Slider _rail1EndSlider = ControlWindowPrimitives.CreateSmoothSlider(20, 1000, 100);
    private readonly NumericStepper _rail1EndNum = ControlWindowPrimitives.CreateStepper(0.02, 1.00, 0.01, 2, 54, "Rail 1 end arc-length fraction [0.02..1.00]");
    private readonly Slider _rail2StartSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 980, 100);
    private readonly NumericStepper _rail2StartNum = ControlWindowPrimitives.CreateStepper(0.00, 0.98, 0.01, 2, 54, "Rail 2 start arc-length fraction [0.00..0.98]");
    private readonly Slider _rail2EndSlider = ControlWindowPrimitives.CreateSmoothSlider(20, 1000, 100);
    private readonly NumericStepper _rail2EndNum = ControlWindowPrimitives.CreateStepper(0.02, 1.00, 0.01, 2, 54, "Rail 2 end arc-length fraction [0.02..1.00]");
    private readonly Slider _gen1StartSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 980, 100);
    private readonly NumericStepper _gen1StartNum = ControlWindowPrimitives.CreateStepper(0.00, 0.98, 0.01, 2, 54, "Gen 1 start arc-length fraction [0.00..0.98]");
    private readonly Slider _gen1EndSlider = ControlWindowPrimitives.CreateSmoothSlider(20, 1000, 100);
    private readonly NumericStepper _gen1EndNum = ControlWindowPrimitives.CreateStepper(0.02, 1.00, 0.01, 2, 54, "Gen 1 end arc-length fraction [0.02..1.00]");

    // Mono-Rail controls
    private readonly Panel _monoSectionPanel = new();
    private readonly DropDown _monoSweepModeDrop = ControlWindowPrimitives.CreateCompactDropDown("Natural", "Parallel");
    private readonly DropDown _fixedCurveDrop = ControlWindowPrimitives.CreateCompactDropDown("Rail", "Gen");
    private readonly Panel _monoXformPanel = new();
    private readonly Slider _rotateXformSlider = ControlWindowPrimitives.CreateSmoothSlider(-360, 360, 45);
    private readonly NumericStepper _rotateXformNum = ControlWindowPrimitives.CreateStepper(-3600.0, 3600.0, 5.0, 1, 58, "Total rotation (deg) along the rail for 1-Gen Mono-Rail");
    private readonly Slider _scaleXformSlider = ControlWindowPrimitives.CreateSmoothSlider(10, 400, 50);
    private readonly NumericStepper _scaleXformNum = ControlWindowPrimitives.CreateStepper(0.05, 20.0, 0.05, 2, 58, "End scale factor along the rail for 1-Gen Mono-Rail");

    // Bi-Rail controls
    private readonly Panel _biSectionPanel = new();
    private readonly DropDown _transformControlDrop = ControlWindowPrimitives.CreateCompactDropDown("Scale", "Non-Prop Scale");
    private readonly DropDown _biSweepModeDrop = ControlWindowPrimitives.CreateCompactDropDown("Proportional");

    // 2-Gen Blend Control
    private readonly Panel _genBlendPanel = new();
    private readonly Slider _genBlendSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 10);
    private readonly NumericStepper _genBlendNum = ControlWindowPrimitives.CreateStepper(0.00, 1.00, 0.01, 2, 56, "Alias Gen. Blend Value (0.5 = equal, ->1 stronger Gen 1, ->0 stronger Gen 2)");

    // Fairing
    private readonly Slider _fairingSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 1000, 100);
    private readonly NumericStepper _fairingNum = ControlWindowPrimitives.CreateStepper(0.000, 1.000, 0.01, 3, 56, "Thin-plate control-net fairing weight");

    // Surface Structure & Auto Continuity Options
    private readonly CheckBox _explicitControlCheck = ControlWindowPrimitives.CreateCheckBox(
        "Explicit Control",
        "Lock explicit U (Rail) / V (Gen) degree and spans (OFF = auto single-knot refinement)");
    private readonly NumericStepper _uDegreeNum = ControlWindowPrimitives.CreateStepper(1, 9, 1, 0, 44, "U Degree along Rail (1..9)");
    private readonly NumericStepper _uSpansNum = ControlWindowPrimitives.CreateStepper(1, 32, 1, 0, 44, "U Spans along Rail (1..32)");
    private readonly NumericStepper _vDegreeNum = ControlWindowPrimitives.CreateStepper(1, 9, 1, 0, 44, "V Degree along Gen (1..9)");
    private readonly NumericStepper _vSpansNum = ControlWindowPrimitives.CreateStepper(1, 32, 1, 0, 44, "V Spans along Gen (1..32)");
    private readonly Panel _autoContinuityPanel = new();
    private readonly Slider _maxNewSpansSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 20, 5);
    private readonly NumericStepper _maxNewSpansNum = ControlWindowPrimitives.CreateStepper(0, 20, 1, 0, 44, "Maximum new spans per axis during Auto refinement (0..20)");
    private readonly CheckBox _insertAtMidpointCheck = ControlWindowPrimitives.CreateCheckBox(
        "Insert at Midpoint",
        "Insert new knots at the midpoint of the worst-error span");
    private readonly Label _resolvedStructureLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        TextAlignment = TextAlignment.Left,
        VerticalAlignment = VerticalAlignment.Center
    };

    // Control Options
    private readonly DropDown _continuityCheckDrop = ControlWindowPrimitives.CreateCompactDropDown(
        "Tool Defined", "G0 Position", "G1 Tangent", "G2 Curvature");
    private readonly CheckBox _showDeviationCombCheck = ControlWindowPrimitives.CreateCheckBox(
        "Deviation Comb",
        "Draw real-time boundary continuity deviation combs in the viewport");
    private readonly Slider _combScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _combScaleNum = ControlWindowPrimitives.CreateStepper(0.0, 10.0, 0.5, 1, 52, "0.0 = Auto-scale; >0 = manual comb scale");
    private readonly CheckBox _showCvHullCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show CV Hull",
        "Display the Rail surface control polygon and CVs");
    private readonly CheckBox _showLabelsCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Labels",
        "Display clickable boundary continuity pill tags in the viewport");
    private readonly CheckBox _createHistoryCheck = ControlWindowPrimitives.CreateCheckBox(
        "Create History",
        "Automatically update the Rail surface when parent boundaries change");
    private readonly DropDown _g2MetricDrop = ControlWindowPrimitives.CreateCompactDropDown("Alias (0-1)", "Rel %");

    // Pinned Footer
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo Rail parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo Rail parameter change (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Reset", 52, "Reset Rail parameters to defaults");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel and close without committing (Esc)");
    private readonly Button _okBtn = ControlWindowPrimitives.CreateButton("OK", 54, "Commit Rail surface (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<RailDefinition>? ParametersChanged;
    public event Action<RailDefinition>? SliderDragging;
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

    public FreeformRailDialog(RailDefinition initialDefinition, bool[] slotHasSurface, bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        for (int i = 0; i < 4; i++)
            _slotHasSurface[i] = slotHasSurface is not null && i < slotHasSurface.Length && slotHasSurface[i];

        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);
        _stepperCommitTimer = new UITimer { Interval = 0.50 };
        _stepperCommitTimer.Elapsed += (_, _) => FlushPendingStepperCommit();

        var edgeColors = MultiBoundaryPreviewConduit.DefaultBoundaryColors;
        for (int i = 0; i < 4; i++)
        {
            var sysCol = edgeColors[i % edgeColors.Length];
            var etoCol = Color.FromArgb(sysCol.R, sysCol.G, sysCol.B);
            var contDrop = CreateBoundaryContinuityDrop(_slotHasSurface[i]);
            contDrop.Width = ColContWidth;
            contDrop.ToolTip = _slotHasSurface[i]
                ? $"{SlotRowTitles[i]} continuity order"
                : $"{SlotRowTitles[i]} has no support surface (G1/G2 unavailable)";

            var lbl = new Label
            {
                Text = SlotRowTitles[i],
                Font = ControlWindowPrimitives.BoldFont,
                TextColor = etoCol,
                Width = ColEdgeWidth,
                VerticalAlignment = VerticalAlignment.Center
            };
            var colCheck = ControlWindowPrimitives.CreateCheckBox("", $"Align interior hull rows with parent surface at {SlotRowTitles[i]}");
            var rebCheck = ControlWindowPrimitives.CreateCheckBox("", $"Rebuild {SlotRowTitles[i]} with uniform chord-length parameterization");
            var badge = new Label
            {
                Text = "—",
                Font = ControlWindowPrimitives.BoldFont,
                Width = ColStatusWidth,
                TextAlignment = TextAlignment.Right,
                VerticalAlignment = VerticalAlignment.Center
            };

            var rowLayout = new TableLayout
            {
                Spacing = new Size(4, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(lbl, false),
                        new TableCell(contDrop, false),
                        new TableCell(WrapCentered(colCheck, ColCollinearWidth), false),
                        new TableCell(WrapCentered(rebCheck, ColRebuildWidth), false),
                        new TableCell(badge, true))
                }
            };

            _rows[i] = new BoundaryRowControls
            {
                RowContainer = new Panel { Content = rowLayout },
                BoundaryLabel = lbl,
                ContinuityDrop = contDrop,
                CollinearCheck = colCheck,
                RebuildCheck = rebCheck,
                StatusBadge = badge
            };

            // Per-boundary footer diagnostic row aligned with the color-coded edge name.
            var diagEdgeLbl = new Label
            {
                Text = SlotRowTitles[i],
                Font = ControlWindowPrimitives.SectionFont,
                TextColor = etoCol,
                Width = 38,
                VerticalAlignment = VerticalAlignment.Center
            };
            var diagMetricsLbl = new Label
            {
                Font = ControlWindowPrimitives.DiagFont,
                TextColor = ControlWindowPrimitives.MutedTextColor,
                Wrap = WrapMode.None,
                VerticalAlignment = VerticalAlignment.Center
            };
            var diagResultLbl = new Label
            {
                Font = ControlWindowPrimitives.SectionFont,
                Width = 30,
                TextAlignment = TextAlignment.Right,
                VerticalAlignment = VerticalAlignment.Center
            };
            var diagRowLayout = new TableLayout
            {
                Spacing = new Size(4, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(diagEdgeLbl, false),
                        new TableCell(diagMetricsLbl, true),
                        new TableCell(diagResultLbl, false))
                }
            };
            _diagRows[i] = new BoundaryDiagRow
            {
                RowContainer = new Panel { Content = diagRowLayout, Visible = false },
                EdgeLabel = diagEdgeLbl,
                MetricsLabel = diagMetricsLbl,
                ResultLabel = diagResultLbl
            };
        }

        // 5th footer diagnostic row summarizing interior generation G0 deviation in 2+ mode.
        var intEdgeLbl = new Label
        {
            Text = "Int",
            Font = ControlWindowPrimitives.SectionFont,
            TextColor = Color.FromArgb(135, 200, 245),
            Width = 38,
            VerticalAlignment = VerticalAlignment.Center
        };
        var intMetricsLbl = new Label
        {
            Font = ControlWindowPrimitives.DiagFont,
            TextColor = ControlWindowPrimitives.MutedTextColor,
            Wrap = WrapMode.None,
            VerticalAlignment = VerticalAlignment.Center
        };
        var intResultLbl = new Label
        {
            Font = ControlWindowPrimitives.SectionFont,
            Width = 30,
            TextAlignment = TextAlignment.Right,
            VerticalAlignment = VerticalAlignment.Center
        };
        _interiorDiagRow = new BoundaryDiagRow
        {
            RowContainer = new Panel
            {
                Visible = false,
                Content = new TableLayout
                {
                    Spacing = new Size(4, 0),
                    Rows =
                    {
                        new TableRow(
                            new TableCell(intEdgeLbl, false),
                            new TableCell(intMetricsLbl, true),
                            new TableCell(intResultLbl, false))
                    }
                }
            },
            EdgeLabel = intEdgeLbl,
            MetricsLabel = intMetricsLbl,
            ResultLabel = intResultLbl
        };

        _allDropDowns =
        [
            _genCountDrop, _railCountDrop,
            _rows[0].ContinuityDrop, _rows[1].ContinuityDrop, _rows[2].ContinuityDrop, _rows[3].ContinuityDrop,
            _monoSweepModeDrop, _fixedCurveDrop,
            _transformControlDrop, _biSweepModeDrop,
            _continuityCheckDrop, _g2MetricDrop
        ];

        _allSteppers =
        [
            _rotateXformNum, _scaleXformNum, _genBlendNum, _fairingNum,
            _rail1StartNum, _rail1EndNum, _rail2StartNum, _rail2EndNum, _gen1StartNum, _gen1EndNum,
            _uDegreeNum, _uSpansNum, _vDegreeNum, _vSpansNum,
            _maxNewSpansNum, _combScaleNum
        ];

        _allSpaceControls =
        [
            _rows[0].CollinearCheck, _rows[0].RebuildCheck,
            _rows[1].CollinearCheck, _rows[1].RebuildCheck,
            _rows[2].CollinearCheck, _rows[2].RebuildCheck,
            _rows[3].CollinearCheck, _rows[3].RebuildCheck,
            _rebuildInteriorGensCheck, _curveSegmentsCheck,
            _explicitControlCheck, _insertAtMidpointCheck,
            _showDeviationCombCheck, _showCvHullCheck, _showLabelsCheck, _createHistoryCheck
        ];

        _allButtons = [_undoBtn, _redoBtn, _resetBtn, _cancelBtn, _okBtn];

        Title = isEditMode ? "Freeform Rail (Edit)" : "Freeform Rail Control";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;
        _okBtn.Text = isEditMode ? "Update" : "OK";

        BuildLayout();
        WireEvents();
        SyncFromDefinition(_definition);
        ApplyAdaptiveSizeAndLocation("Rail", BaseClientWidth, BaseClientHeight);
    }

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _okBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;
        // Generation/Rail curve counts can only be changed prior to geometry selection.
        _genCountDrop.Enabled = active;
        _railCountDrop.Enabled = active;

        if (active)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Step 1: Select Gen 1 curve or surface edge";
            _boundaryDiagPanel.Visible = false;
            _diagnosticsLabel.Visible = true;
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
        _boundaryDiagPanel.Visible = false;
        _diagnosticsLabel.Visible = true;
        _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
    }

    public void FlushPendingEdits() => FlushPendingStepperCommit();

    public void UpdateBoundaryCapabilities(bool[] slotHasSurface)
    {
        if (slotHasSurface is null)
            return;

        bool prevSuppress = _suppressEvents;
        _suppressEvents = true;
        try
        {
            for (int i = 0; i < 4 && i < slotHasSurface.Length; i++)
            {
                _slotHasSurface[i] = slotHasSurface[i];
                var dd = _rows[i].ContinuityDrop;
                dd.Items.Clear();
                dd.Items.Add("Free");
                dd.Items.Add("G0");
                if (_slotHasSurface[i])
                {
                    dd.Items.Add("G1");
                    dd.Items.Add("G2");
                }
                dd.ToolTip = _slotHasSurface[i]
                    ? $"{SlotRowTitles[i]} continuity order"
                    : $"{SlotRowTitles[i]} has no support surface (G1/G2 unavailable)";
            }
        }
        finally
        {
            _suppressEvents = prevSuppress;
        }
    }

    public RailDefinition GetCurrentDefinitionSnapshot()
    {
        FlushPendingEdits();
        SyncDefinitionFromControls();
        return _definition.Clone();
    }

    private void BuildLayout()
    {
        var bodyStack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 4,
            Padding = new Padding(4, 3, 4, 4)
        };

        // 1. Curve Counts (Generation & Rail Curves)
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Generation & Rail Curves"));
        bodyStack.Items.Add(new TableLayout
        {
            Spacing = new Size(4, 2),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Gen Curves", 66), false),
                    new TableCell(_genCountDrop, true),
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Rail Curves", 64), false),
                    new TableCell(_railCountDrop, true))
            }
        });

        // 2. Boundary Continuity Table
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Boundary Continuity"));
        bodyStack.Items.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Edge", ColEdgeWidth), false),
                    new TableCell(MakeClickableHeader("Continuity", ColContWidth, "Click to cycle all active boundaries (G0 -> G1 -> G2 -> G0)", OnBatchCycleContinuity), false),
                    new TableCell(MakeClickableHeader("Collinear", ColCollinearWidth, "Click to toggle Collinear on all eligible G1/G2 boundaries", OnBatchToggleCollinear), false),
                    new TableCell(MakeClickableHeader("Rebuild", ColRebuildWidth, "Click to toggle Rebuild on all active boundaries", OnBatchToggleRebuild), false),
                    new TableCell(new Label
                    {
                        Text = "Status",
                        Font = ControlWindowPrimitives.DiagFont,
                        TextColor = ControlWindowPrimitives.MutedTextColor,
                        Width = ColStatusWidth,
                        TextAlignment = TextAlignment.Right,
                        VerticalAlignment = VerticalAlignment.Center
                    }, true))
            }
        });

        for (int i = 0; i < 4; i++)
            bodyStack.Items.Add(_rows[i].RowContainer);

        _multiGenPanel.Content = _rebuildInteriorGensCheck;
        bodyStack.Items.Add(_multiGenPanel);

        // 2b. Curve Segments (1-Gen partial arc-length range)
        _rail2RangePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 2,
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("R2 Start", _rail2StartSlider, _rail2StartNum, 58),
                ControlWindowPrimitives.MakeSliderRow("R2 End", _rail2EndSlider, _rail2EndNum, 58)
            }
        };
        _gen1RangePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 2,
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("G1 Start", _gen1StartSlider, _gen1StartNum, 58),
                ControlWindowPrimitives.MakeSliderRow("G1 End", _gen1EndSlider, _gen1EndNum, 58)
            }
        };
        _curveSegmentsPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 2,
            Padding = new Padding(10, 0, 0, 2),
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("R1 Start", _rail1StartSlider, _rail1StartNum, 58),
                ControlWindowPrimitives.MakeSliderRow("R1 End", _rail1EndSlider, _rail1EndNum, 58),
                _rail2RangePanel,
                _gen1RangePanel
            }
        };
        _curveSegmentsSectionPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 2,
            Items = { _curveSegmentsCheck, _curveSegmentsPanel }
        };
        bodyStack.Items.Add(_curveSegmentsSectionPanel);

        // 3. Mono-Rail Settings
        _monoXformPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("Rotate Xform", _rotateXformSlider, _rotateXformNum, 74),
                ControlWindowPrimitives.MakeSliderRow("Scale Xform", _scaleXformSlider, _scaleXformNum, 74)
            }
        };

        _monoSectionPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Mono-Rail Settings"),
                ControlWindowPrimitives.MakeLabeledRow("Sweep Mode", _monoSweepModeDrop, 74),
                ControlWindowPrimitives.MakeLabeledRow("Fixed Curve", _fixedCurveDrop, 74),
                _monoXformPanel
            }
        };
        bodyStack.Items.Add(_monoSectionPanel);

        // 4. Bi-Rail Settings
        _biSectionPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Bi-Rail Settings"),
                ControlWindowPrimitives.MakeLabeledRow("Transform", _transformControlDrop, 74),
                ControlWindowPrimitives.MakeLabeledRow("Sweep Mode", _biSweepModeDrop, 74)
            }
        };
        bodyStack.Items.Add(_biSectionPanel);

        // 5. 2-Gen Blend Control & Fairing
        _genBlendPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Blend Control"),
                ControlWindowPrimitives.MakeSliderRow("Gen. Blend", _genBlendSlider, _genBlendNum, 74)
            }
        };
        bodyStack.Items.Add(_genBlendPanel);
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Fairing", _fairingSlider, _fairingNum, 74));

        // 6. Surface Structure (Explicit vs Auto)
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Surface Structure"));
        bodyStack.Items.Add(_explicitControlCheck);
        bodyStack.Items.Add(new TableLayout
        {
            Spacing = new Size(4, 2),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("U (Rail) Deg", 68), false),
                    new TableCell(_uDegreeNum, false),
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Spans", 38), false),
                    new TableCell(_uSpansNum, false),
                    new TableCell(null, true)),
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("V (Gen) Deg", 68), false),
                    new TableCell(_vDegreeNum, false),
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Spans", 38), false),
                    new TableCell(_vSpansNum, false),
                    new TableCell(null, true))
            }
        });

        _autoContinuityPanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(0, 2, 0, 1),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Continuity Options"),
                ControlWindowPrimitives.MakeSliderRow("Max Spans", _maxNewSpansSlider, _maxNewSpansNum, 74),
                _insertAtMidpointCheck
            }
        };
        bodyStack.Items.Add(_autoContinuityPanel);
        bodyStack.Items.Add(_resolvedStructureLabel);

        // 7. Control Options
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Control Options"));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Check", _continuityCheckDrop, 74));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_showDeviationCombCheck, _showLabelsCheck));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Comb Scale", _combScaleSlider, _combScaleNum, 74));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_showCvHullCheck, _createHistoryCheck));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("G2 Metric", _g2MetricDrop, 74));

        // Pinned Footer
        var diagStack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 1
        };
        for (int i = 0; i < 4; i++)
            diagStack.Items.Add(_diagRows[i].RowContainer);
        diagStack.Items.Add(_interiorDiagRow.RowContainer);
        _boundaryDiagPanel.Content = diagStack;
        _boundaryDiagPanel.Visible = false;

        var buttonRow = new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_undoBtn, false),
                    new TableCell(_redoBtn, false),
                    new TableCell(_resetBtn, false),
                    new TableCell(null, true),
                    new TableCell(_cancelBtn, false),
                    new TableCell(_okBtn, false))
            }
        };

        var footerStack = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Padding = new Padding(6, 4, 6, 6),
            Items =
            {
                ControlWindowPrimitives.CreateDivider(),
                _statusLabel,
                _boundaryDiagPanel,
                _diagnosticsLabel,
                buttonRow
            }
        };

        Content = new TableLayout
        {
            Rows =
            {
                new TableRow(new TableCell(ControlWindowPrimitives.CreateVerticalScrollable(bodyStack), true)) { ScaleHeight = true },
                new TableRow(new TableCell(footerStack, true)) { ScaleHeight = false }
            }
        };
    }

    private void WireEvents()
    {
        _genCountDrop.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        _railCountDrop.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };

        for (int i = 0; i < 4; i++)
        {
            int idx = i;
            _rows[idx].ContinuityDrop.SelectedIndexChanged += (_, _) =>
            {
                if (_suppressEvents) return;
                UpdateConditionalVisibility();
                EmitChanged();
            };
            _rows[idx].CollinearCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
            _rows[idx].RebuildCheck.CheckedChanged += (_, _) =>
            {
                if (_suppressEvents) return;
                UpdateConditionalVisibility();
                EmitChanged();
            };
        }

        _monoSweepModeDrop.SelectedIndexChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _fixedCurveDrop.SelectedIndexChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _rebuildInteriorGensCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _curveSegmentsCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };
        WireRangePair(_rail1StartSlider, _rail1StartNum, _rail1EndSlider, _rail1EndNum);
        WireRangePair(_rail2StartSlider, _rail2StartNum, _rail2EndSlider, _rail2EndNum);
        WireRangePair(_gen1StartSlider, _gen1StartNum, _gen1EndSlider, _gen1EndNum);

        _rotateXformSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _rotateXformNum.Value = _rotateXformSlider.Value;
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _rotateXformSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _rotateXformNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _rotateXformSlider.Value = System.Math.Clamp((int)System.Math.Round(_rotateXformNum.Value), _rotateXformSlider.MinValue, _rotateXformSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        _scaleXformSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _scaleXformNum.Value = _scaleXformSlider.Value / 100.0;
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _scaleXformSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _scaleXformNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _scaleXformSlider.Value = System.Math.Clamp((int)System.Math.Round(_scaleXformNum.Value * 100.0), _scaleXformSlider.MinValue, _scaleXformSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        _transformControlDrop.SelectedIndexChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _biSweepModeDrop.SelectedIndexChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };

        _genBlendSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _genBlendNum.Value = _genBlendSlider.Value / 100.0;
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _genBlendSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _genBlendNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _genBlendSlider.Value = System.Math.Clamp((int)System.Math.Round(_genBlendNum.Value * 100.0), 0, 100);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        _fairingSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _fairingNum.Value = _fairingSlider.Value / 1000.0;
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _fairingSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _fairingNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _fairingSlider.Value = System.Math.Clamp((int)System.Math.Round(_fairingNum.Value * 1000.0), 0, 1000);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        _explicitControlCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateConditionalVisibility();
            EmitChanged();
        };

        _uDegreeNum.ValueChanged += (_, _) => { if (!_suppressEvents) EmitStepperChanged(); };
        _uSpansNum.ValueChanged += (_, _) => { if (!_suppressEvents) EmitStepperChanged(); };
        _vDegreeNum.ValueChanged += (_, _) => { if (!_suppressEvents) EmitStepperChanged(); };
        _vSpansNum.ValueChanged += (_, _) => { if (!_suppressEvents) EmitStepperChanged(); };

        _maxNewSpansSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _maxNewSpansNum.Value = _maxNewSpansSlider.Value;
            _suppressEvents = false;
            EmitSliderDragging();
        };
        _maxNewSpansSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        _maxNewSpansNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _maxNewSpansSlider.Value = System.Math.Clamp((int)System.Math.Round(_maxNewSpansNum.Value), 0, 20);
            _suppressEvents = false;
            EmitStepperChanged();
        };
        _insertAtMidpointCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };

        _continuityCheckDrop.SelectedIndexChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _showDeviationCombCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _combScaleSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _combScaleNum.Value = _combScaleSlider.Value / 10.0;
            _suppressEvents = false;
            EmitChanged();
        };
        _combScaleNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            _combScaleSlider.Value = System.Math.Clamp((int)System.Math.Round(_combScaleNum.Value * 10.0), 0, 100);
            _suppressEvents = false;
            EmitStepperChanged();
        };
        _showCvHullCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _showLabelsCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _createHistoryCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };
        _g2MetricDrop.SelectedIndexChanged += (_, _) => { if (!_suppressEvents) EmitChanged(); };

        // Mandatory 500ms keyboard debounce on all NumericSteppers to prevent focus bounce to Rhino CLI.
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

        _undoBtn.Click += (_, _) => { FlushPendingStepperCommit(); UndoRequested?.Invoke(); };
        _redoBtn.Click += (_, _) => { FlushPendingStepperCommit(); RedoRequested?.Invoke(); };
        _resetBtn.Click += (_, _) => { FlushPendingStepperCommit(); ResetRequested?.Invoke(); };
        _cancelBtn.Click += (_, _) => CancelRequested?.Invoke();
        _okBtn.Click += (_, _) => { FlushPendingStepperCommit(); CommitRequested?.Invoke(); };

        AttachStandardShortcuts(
            onUndo: () => { if (!_preSelectionMode) UndoRequested?.Invoke(); },
            onRedo: () => { if (!_preSelectionMode) RedoRequested?.Invoke(); },
            onCancel: () => CancelRequested?.Invoke(),
            onConfirm: () => { if (!_preSelectionMode) CommitRequested?.Invoke(); },
            beforeInvoke: FlushPendingStepperCommit);
    }

    public void SyncFromDefinition(RailDefinition def)
    {
        _definition = def.Clone();
        _suppressEvents = true;
        try
        {
            var p = _definition.Parameters;
            _genCountDrop.SelectedIndex = p.EffectiveGenerationCount >= 3 ? 2 : (p.EffectiveGenerationCount == 2 ? 1 : 0);
            _railCountDrop.SelectedIndex = p.EffectiveRailCount == 2 ? 1 : 0;
            _rebuildInteriorGensCheck.Checked = p.RebuildInteriorGens;
            _curveSegmentsCheck.Checked = p.CurveSegments;
            SyncRangePairValues(_rail1StartSlider, _rail1StartNum, _rail1EndSlider, _rail1EndNum, p.Rail1RangeStart, p.Rail1RangeEnd);
            SyncRangePairValues(_rail2StartSlider, _rail2StartNum, _rail2EndSlider, _rail2EndNum, p.Rail2RangeStart, p.Rail2RangeEnd);
            SyncRangePairValues(_gen1StartSlider, _gen1StartNum, _gen1EndSlider, _gen1EndNum, p.Gen1RangeStart, p.Gen1RangeEnd);

            for (int i = 0; i < 4; i++)
            {
                var edge = p.GetBoundary(i);
                var eff = RailParameters.ResolveEffectiveContinuity(edge.Continuity, p.IsBoundaryActive(i), _slotHasSurface[i]);
                int maxIdx = _rows[i].ContinuityDrop.Items.Count - 1;
                _rows[i].ContinuityDrop.SelectedIndex = System.Math.Clamp((int)eff, 0, maxIdx);
                _rows[i].CollinearCheck.Checked = edge.Collinear;
                _rows[i].RebuildCheck.Checked = edge.Rebuild;
            }

            _monoSweepModeDrop.SelectedIndex = System.Math.Clamp((int)p.MonoSweepMode, 0, _monoSweepModeDrop.Items.Count - 1);
            _fixedCurveDrop.SelectedIndex = System.Math.Clamp((int)p.FixedCurve, 0, _fixedCurveDrop.Items.Count - 1);
            _rotateXformNum.Value = System.Math.Clamp(p.RotateXformDeg, _rotateXformNum.MinValue, _rotateXformNum.MaxValue);
            _rotateXformSlider.Value = System.Math.Clamp((int)System.Math.Round(p.RotateXformDeg), _rotateXformSlider.MinValue, _rotateXformSlider.MaxValue);
            _scaleXformNum.Value = System.Math.Clamp(p.ScaleXform, _scaleXformNum.MinValue, _scaleXformNum.MaxValue);
            _scaleXformSlider.Value = System.Math.Clamp((int)System.Math.Round(p.ScaleXform * 100.0), _scaleXformSlider.MinValue, _scaleXformSlider.MaxValue);

            _transformControlDrop.SelectedIndex = System.Math.Clamp((int)p.TransformControl, 0, _transformControlDrop.Items.Count - 1);
            _biSweepModeDrop.SelectedIndex = System.Math.Clamp((int)p.BiSweepMode, 0, _biSweepModeDrop.Items.Count - 1);

            _genBlendNum.Value = System.Math.Clamp(p.GenBlendValue, 0.0, 1.0);
            _genBlendSlider.Value = System.Math.Clamp((int)System.Math.Round(p.GenBlendValue * 100.0), 0, 100);

            _fairingNum.Value = System.Math.Clamp(p.FairingWeight, 0.0, 1.0);
            _fairingSlider.Value = System.Math.Clamp((int)System.Math.Round(p.FairingWeight * 1000.0), 0, 1000);

            _explicitControlCheck.Checked = p.ExplicitControl;
            _uDegreeNum.Value = System.Math.Clamp(p.UDegree, 1, 9);
            _uSpansNum.Value = System.Math.Clamp(p.USpans, 1, 32);
            _vDegreeNum.Value = System.Math.Clamp(p.VDegree, 1, 9);
            _vSpansNum.Value = System.Math.Clamp(p.VSpans, 1, 32);
            _maxNewSpansNum.Value = System.Math.Clamp(p.MaxNewSpans, 0, 20);
            _maxNewSpansSlider.Value = System.Math.Clamp(p.MaxNewSpans, 0, 20);
            _insertAtMidpointCheck.Checked = p.InsertAtMidpoint;

            _continuityCheckDrop.SelectedIndex = System.Math.Clamp((int)p.ContinuityCheck, 0, _continuityCheckDrop.Items.Count - 1);
            _showDeviationCombCheck.Checked = _definition.ShowDeviationComb;
            _combScaleNum.Value = System.Math.Clamp(_definition.CombScale, 0.0, 10.0);
            _combScaleSlider.Value = System.Math.Clamp((int)System.Math.Round(_definition.CombScale * 10.0), 0, 100);
            _showCvHullCheck.Checked = _definition.ShowControlPolygon;
            _showLabelsCheck.Checked = _definition.ShowContinuityLabels;
            _createHistoryCheck.Checked = _definition.AutoUpdateHistory;
            _g2MetricDrop.SelectedIndex = System.Math.Clamp((int)_definition.G2Metric, 0, 1);

            UpdateConditionalVisibility();
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    public void SetUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = !_preSelectionMode && canUndo;
        _redoBtn.Enabled = !_preSelectionMode && canRedo;
    }

    public void UpdateDiagnostics(
        RailSolveResult? result,
        string? errorMessage,
        bool[] boundaryActive,
        bool[] boundaryHasSurface,
        double modelAbsoluteTolerance,
        int warningArrowCount = 0)
    {
        if (result is null || !result.Success || result.Surface is null)
        {
            _statusLabel.TextColor = Color.FromArgb(200, 45, 45);
            _statusLabel.Text = "Failed";
            _boundaryDiagPanel.Visible = false;
            _diagnosticsLabel.Visible = true;
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = errorMessage ?? result?.ErrorMessage ?? "Rail solver failed.";
            _diagnosticsLabel.ToolTip = string.Empty;
            _resolvedStructureLabel.Text = "Structure: —";
            for (int i = 0; i < 4; i++)
            {
                _rows[i].StatusBadge.Text = "—";
                _rows[i].StatusBadge.TextColor = ControlWindowPrimitives.MutedTextColor;
                _diagRows[i].RowContainer.Visible = false;
            }
            _interiorDiagRow.RowContainer.Visible = false;
            return;
        }

        var srf = result.Surface;
        string modeTag = _definition.Parameters.ExplicitControl ? "Explicit" : "Auto";
        _resolvedStructureLabel.Text =
            $"Resolved [{modeTag}]: U(deg={srf.UDegree}, sp={srf.USpans}) × V(deg={srf.VDegree}, sp={srf.VSpans})";

        bool allPass = true;
        bool anyEvaluated = false;
        var checkMode = _definition.Parameters.ContinuityCheck;
        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);

        _boundaryDiagPanel.Visible = true;

        for (int i = 0; i < 4; i++)
        {
            bool active = boundaryActive is not null && i < boundaryActive.Length && boundaryActive[i];
            if (!active)
            {
                _rows[i].StatusBadge.Text = "—";
                _rows[i].StatusBadge.TextColor = ControlWindowPrimitives.MutedTextColor;
                _rows[i].StatusBadge.ToolTip = string.Empty;
                _diagRows[i].RowContainer.Visible = false;
                continue;
            }

            bool hasSurf = boundaryHasSurface is not null && i < boundaryHasSurface.Length && boundaryHasSurface[i];
            var eff = result.EffectiveContinuities is { Length: >= 4 }
                ? result.EffectiveContinuities[i]
                : RailParameters.ResolveEffectiveContinuity(_definition.Parameters.GetBoundary(i).Continuity, active, hasSurf);
            var m = result.GetBoundaryMetrics(i);

            Interaction.RailDisplayConduit.ResolveCheckOrderForDisplay(
                checkMode, eff, hasSurf, m, _definition.G2Metric, g0Tol,
                out _, out bool shouldEvaluate);

            string g2Str = _definition.G2Metric == G2MetricMode.RelativePercent
                ? $"{m.MaxCurvatureRelativeError * 100.0:F1}%"
                : $"{m.MaxCurvatureAliasError:F3}";
            _rows[i].StatusBadge.ToolTip = hasSurf
                ? $"{SlotRowTitles[i]}: G0={m.MaxPositionError:F4} | G1={m.MaxTangentAngleDeg:F3}° | G2={g2Str}"
                : $"{SlotRowTitles[i]}: G0={m.MaxPositionError:F4}";

            var diagRow = _diagRows[i];
            diagRow.RowContainer.Visible = true;
            diagRow.MetricsLabel.Text = hasSurf
                ? $"G0={m.MaxPositionError:F4} | G1={m.MaxTangentAngleDeg:F3}° | G2={g2Str}"
                : $"G0={m.MaxPositionError:F4} (Curve)";

            if (!shouldEvaluate)
            {
                _rows[i].StatusBadge.Text = "Free";
                _rows[i].StatusBadge.TextColor = ControlWindowPrimitives.MutedTextColor;
                diagRow.ResultLabel.Text = "Free";
                diagRow.ResultLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
                diagRow.MetricsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
                continue;
            }

            anyEvaluated = true;
            bool pass = Interaction.RailDisplayConduit.EvaluateBoundaryPassForCheck(
                checkMode, eff, hasSurf, m, _definition.G2Metric, g0Tol);
            if (!pass)
                allPass = false;

            var statusColor = pass ? Color.FromArgb(30, 150, 65) : Color.FromArgb(205, 45, 45);
            _rows[i].StatusBadge.Text = pass ? "OK" : "FAIL";
            _rows[i].StatusBadge.TextColor = statusColor;
            diagRow.ResultLabel.Text = pass ? "✓" : "✗";
            diagRow.ResultLabel.TextColor = statusColor;
            diagRow.MetricsLabel.TextColor = pass ? ControlWindowPrimitives.MutedTextColor : Color.FromArgb(205, 45, 45);
        }

        if (_definition.Parameters.HasMultiGen && result.InteriorGenErrors.Count > 0)
        {
            anyEvaluated = true;
            bool intPass = result.MaxInteriorGenError <= g0Tol;
            if (!intPass)
                allPass = false;

            var intStatusColor = intPass ? Color.FromArgb(30, 150, 65) : Color.FromArgb(205, 45, 45);
            _interiorDiagRow.RowContainer.Visible = true;
            _interiorDiagRow.EdgeLabel.Text = $"Int×{result.InteriorGenErrors.Count}";
            _interiorDiagRow.MetricsLabel.Text = $"Max G0={result.MaxInteriorGenError:F4}";
            _interiorDiagRow.MetricsLabel.TextColor = intPass ? ControlWindowPrimitives.MutedTextColor : Color.FromArgb(205, 45, 45);
            _interiorDiagRow.ResultLabel.Text = intPass ? "✓" : "✗";
            _interiorDiagRow.ResultLabel.TextColor = intStatusColor;
        }
        else
        {
            _interiorDiagRow.RowContainer.Visible = false;
        }

        string checkPrefix = checkMode == AlignContinuityCheckType.ToolDefined ? string.Empty : $"[{checkMode}] ";
        string cornerSuffix = warningArrowCount > 0 ? $" ({warningArrowCount} corner warning)" : string.Empty;

        if (!anyEvaluated)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _statusLabel.Text = $"{checkPrefix}All Boundaries Free";
        }
        else if (allPass)
        {
            _statusLabel.TextColor = Color.FromArgb(30, 150, 65);
            _statusLabel.Text = $"{checkPrefix}OK{cornerSuffix}";
        }
        else
        {
            _statusLabel.TextColor = Color.FromArgb(205, 115, 20);
            _statusLabel.Text = $"{checkPrefix}Out of Tolerance{cornerSuffix}";
        }

        if (result.Warnings.Count > 0)
        {
            _diagnosticsLabel.Visible = true;
            _diagnosticsLabel.TextColor = Color.FromArgb(195, 115, 20);
            _diagnosticsLabel.Text = $"⚠ {result.Warnings[0]}";
            _diagnosticsLabel.ToolTip = string.Join("\n", result.Warnings);
        }
        else
        {
            _diagnosticsLabel.Visible = false;
            _diagnosticsLabel.Text = string.Empty;
            _diagnosticsLabel.ToolTip = string.Empty;
        }
    }

    private void UpdateConditionalVisibility()
    {
        bool hasGen2 = _genCountDrop.SelectedIndex >= 1;
        bool isMultiGen = _genCountDrop.SelectedIndex == 2;
        bool isBiRail = _railCountDrop.SelectedIndex == 1;
        bool isMono = !isBiRail;

        _rows[0].RowContainer.Visible = true;
        _rows[1].RowContainer.Visible = hasGen2;
        _rows[2].RowContainer.Visible = true;
        _rows[3].RowContainer.Visible = isBiRail;

        string genEndLabel = isMultiGen
            ? (_preSelectionMode ? "Gen Last" : $"Gen {_definition.Parameters.EffectiveGenerationCount}")
            : "Gen 2";
        _rows[1].BoundaryLabel.Text = genEndLabel;
        _diagRows[1].EdgeLabel.Text = genEndLabel;
        _multiGenPanel.Visible = isMultiGen;

        for (int i = 0; i < 4; i++)
        {
            var cont = (RailEdgeContinuity)System.Math.Clamp(_rows[i].ContinuityDrop.SelectedIndex, 0, 3);
            _rows[i].CollinearCheck.Enabled = _slotHasSurface[i] && cont >= RailEdgeContinuity.G1;
        }

        _monoSectionPanel.Visible = isMono;
        _monoXformPanel.Visible = isMono && !hasGen2;

        _curveSegmentsSectionPanel.Visible = !hasGen2;
        bool segsOn = !hasGen2 && _curveSegmentsCheck.Checked == true;
        _curveSegmentsPanel.Visible = segsOn;
        _rail2RangePanel.Visible = segsOn && isBiRail;
        _gen1RangePanel.Visible = segsOn && isMono;

        _biSectionPanel.Visible = isBiRail;
        bool anyRailRebuild = (_rows[2].RebuildCheck.Checked == true) || (isBiRail && _rows[3].RebuildCheck.Checked == true);
        _biSweepModeDrop.Enabled = isBiRail && anyRailRebuild;

        _genBlendPanel.Visible = _genCountDrop.SelectedIndex == 1;

        bool explicitOn = _explicitControlCheck.Checked == true;
        _uDegreeNum.Enabled = explicitOn;
        _uSpansNum.Enabled = explicitOn;
        _vDegreeNum.Enabled = explicitOn;
        _vSpansNum.Enabled = explicitOn;
        _autoContinuityPanel.Visible = !explicitOn;

        bool combOn = _showDeviationCombCheck.Checked == true;
        _combScaleSlider.Enabled = combOn;
        _combScaleNum.Enabled = combOn;
    }

    private void SyncDefinitionFromControls()
    {
        var p = _definition.Parameters;
        int genCount = _genCountDrop.SelectedIndex switch
        {
            2 => System.Math.Max(p.EffectiveGenerationCount, 3),
            1 => 2,
            _ => 1
        };
        int railCount = _railCountDrop.SelectedIndex == 1 ? 2 : 1;

        p = p with
        {
            GenerationCount = genCount,
            RailCount = railCount,
            RebuildInteriorGens = _rebuildInteriorGensCheck.Checked == true,
            CurveSegments = _curveSegmentsCheck.Checked == true,
            Rail1RangeStart = ClampRangeStart(_rail1StartNum.Value),
            Rail1RangeEnd = ClampRangeEnd(_rail1StartNum.Value, _rail1EndNum.Value),
            Rail2RangeStart = ClampRangeStart(_rail2StartNum.Value),
            Rail2RangeEnd = ClampRangeEnd(_rail2StartNum.Value, _rail2EndNum.Value),
            Gen1RangeStart = ClampRangeStart(_gen1StartNum.Value),
            Gen1RangeEnd = ClampRangeEnd(_gen1StartNum.Value, _gen1EndNum.Value)
        };

        for (int i = 0; i < 4; i++)
        {
            var cont = (RailEdgeContinuity)System.Math.Clamp(_rows[i].ContinuityDrop.SelectedIndex, 0, 3);
            p = p.WithBoundary(i, new RailEdgeSettings
            {
                Continuity = cont,
                Collinear = _rows[i].CollinearCheck.Checked == true,
                Rebuild = _rows[i].RebuildCheck.Checked == true
            });
        }

        _definition.Parameters = p with
        {
            MonoSweepMode = (MonoRailSweepMode)System.Math.Clamp(_monoSweepModeDrop.SelectedIndex, 0, 1),
            FixedCurve = (RailFixedCurve)System.Math.Clamp(_fixedCurveDrop.SelectedIndex, 0, 1),
            RotateXformDeg = _rotateXformNum.Value,
            ScaleXform = System.Math.Max(_scaleXformNum.Value, 0.05),
            TransformControl = (BiRailTransformControl)System.Math.Clamp(_transformControlDrop.SelectedIndex, 0, 1),
            BiSweepMode = (BiRailSweepMode)System.Math.Clamp(_biSweepModeDrop.SelectedIndex, 0, 0),
            GenBlendValue = System.Math.Clamp(_genBlendNum.Value, 0.0, 1.0),
            FairingWeight = System.Math.Clamp(_fairingNum.Value, 0.0, 1.0),
            ExplicitControl = _explicitControlCheck.Checked == true,
            UDegree = System.Math.Clamp((int)System.Math.Round(_uDegreeNum.Value), 1, 9),
            USpans = System.Math.Clamp((int)System.Math.Round(_uSpansNum.Value), 1, 32),
            VDegree = System.Math.Clamp((int)System.Math.Round(_vDegreeNum.Value), 1, 9),
            VSpans = System.Math.Clamp((int)System.Math.Round(_vSpansNum.Value), 1, 32),
            MaxNewSpans = System.Math.Clamp((int)System.Math.Round(_maxNewSpansNum.Value), 0, 20),
            InsertAtMidpoint = _insertAtMidpointCheck.Checked == true,
            ContinuityCheck = (AlignContinuityCheckType)System.Math.Clamp(_continuityCheckDrop.SelectedIndex, 0, 3)
        };

        _definition.ShowDeviationComb = _showDeviationCombCheck.Checked == true;
        _definition.CombScale = System.Math.Clamp(_combScaleNum.Value, 0.0, 10.0);
        _definition.ShowControlPolygon = _showCvHullCheck.Checked == true;
        _definition.ShowContinuityLabels = _showLabelsCheck.Checked == true;
        _definition.AutoUpdateHistory = _createHistoryCheck.Checked == true;
        _definition.G2Metric = (G2MetricMode)System.Math.Clamp(_g2MetricDrop.SelectedIndex, 0, 1);
    }

    /// <summary>
    /// Fast drag-time sync updating only Curve Segments range sliders/steppers without re-emitting events.
    /// </summary>
    public void SyncDragRangesOnly(RailParameters p)
    {
        bool prev = _suppressEvents;
        _suppressEvents = true;
        try
        {
            SyncRangePairValues(_rail1StartSlider, _rail1StartNum, _rail1EndSlider, _rail1EndNum, p.Rail1RangeStart, p.Rail1RangeEnd);
            SyncRangePairValues(_rail2StartSlider, _rail2StartNum, _rail2EndSlider, _rail2EndNum, p.Rail2RangeStart, p.Rail2RangeEnd);
            SyncRangePairValues(_gen1StartSlider, _gen1StartNum, _gen1EndSlider, _gen1EndNum, p.Gen1RangeStart, p.Gen1RangeEnd);
        }
        finally
        {
            _suppressEvents = prev;
        }
    }

    private void WireRangePair(Slider sSlider, NumericStepper sNum, Slider eSlider, NumericStepper eNum)
    {
        const double gap = RailParameters.MinCurveSegmentGap;
        sSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double v = System.Math.Clamp(sSlider.Value / 1000.0, 0.0, System.Math.Max(0.0, eNum.Value - gap));
            sNum.Value = v;
            sSlider.Value = (int)System.Math.Round(v * 1000.0);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        sSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        sNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double v = System.Math.Clamp(sNum.Value, 0.0, System.Math.Max(0.0, eNum.Value - gap));
            sNum.Value = v;
            sSlider.Value = System.Math.Clamp((int)System.Math.Round(v * 1000.0), sSlider.MinValue, sSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };

        eSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double v = System.Math.Clamp(eSlider.Value / 1000.0, System.Math.Min(1.0, sNum.Value + gap), 1.0);
            eNum.Value = v;
            eSlider.Value = (int)System.Math.Round(v * 1000.0);
            _suppressEvents = false;
            EmitSliderDragging();
        };
        eSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();
        eNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            double v = System.Math.Clamp(eNum.Value, System.Math.Min(1.0, sNum.Value + gap), 1.0);
            eNum.Value = v;
            eSlider.Value = System.Math.Clamp((int)System.Math.Round(v * 1000.0), eSlider.MinValue, eSlider.MaxValue);
            _suppressEvents = false;
            EmitStepperChanged();
        };
    }

    private static void SyncRangePairValues(
        Slider sSlider, NumericStepper sNum, Slider eSlider, NumericStepper eNum, double start, double end)
    {
        double s = ClampRangeStart(start);
        double e = ClampRangeEnd(s, end);
        sNum.Value = s;
        sSlider.Value = System.Math.Clamp((int)System.Math.Round(s * 1000.0), sSlider.MinValue, sSlider.MaxValue);
        eNum.Value = e;
        eSlider.Value = System.Math.Clamp((int)System.Math.Round(e * 1000.0), eSlider.MinValue, eSlider.MaxValue);
    }

    private static double ClampRangeStart(double s) =>
        double.IsFinite(s) ? System.Math.Clamp(s, 0.0, 1.0 - RailParameters.MinCurveSegmentGap) : 0.0;

    private static double ClampRangeEnd(double s, double e)
    {
        double start = ClampRangeStart(s);
        return double.IsFinite(e) ? System.Math.Clamp(e, start + RailParameters.MinCurveSegmentGap, 1.0) : 1.0;
    }

    private void EmitChanged()
    {
        SyncDefinitionFromControls();
        ParametersChanged?.Invoke(_definition.Clone());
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
        if (!_pendingStepperCommit)
            return;

        _pendingStepperCommit = false;
        EmitChanged();
    }

    private void EmitSliderDragging()
    {
        SyncDefinitionFromControls();
        _sliderSettleGuard.NotifyDragTick();
        SliderDragging?.Invoke(_definition.Clone());
    }

    private void CompleteSliderDrag() => SliderDragCompleted?.Invoke();

    private void OnBatchCycleContinuity()
    {
        FlushPendingStepperCommit();
        bool hasGen2 = _genCountDrop.SelectedIndex == 1;
        bool isBiRail = _railCountDrop.SelectedIndex == 1;

        var target = RailEdgeContinuity.G0;
        for (int i = 0; i < 4; i++)
        {
            if ((i == 1 && !hasGen2) || (i == 3 && !isBiRail))
                continue;
            if (!_slotHasSurface[i])
                continue;

            var cur = (RailEdgeContinuity)System.Math.Clamp(_rows[i].ContinuityDrop.SelectedIndex, 0, 3);
            target = cur switch
            {
                RailEdgeContinuity.G0 => RailEdgeContinuity.G1,
                RailEdgeContinuity.G1 => RailEdgeContinuity.G2,
                _ => RailEdgeContinuity.G0
            };
            break;
        }

        _suppressEvents = true;
        try
        {
            for (int i = 0; i < 4; i++)
            {
                if ((i == 1 && !hasGen2) || (i == 3 && !isBiRail))
                    continue;
                int idx = _slotHasSurface[i] ? (int)target : (int)RailEdgeContinuity.G0;
                _rows[i].ContinuityDrop.SelectedIndex = System.Math.Clamp(idx, 0, _rows[i].ContinuityDrop.Items.Count - 1);
            }
            UpdateConditionalVisibility();
        }
        finally
        {
            _suppressEvents = false;
        }

        EmitChanged();
    }

    private void OnBatchToggleCollinear()
    {
        FlushPendingStepperCommit();
        bool hasGen2 = _genCountDrop.SelectedIndex == 1;
        bool isBiRail = _railCountDrop.SelectedIndex == 1;

        bool anyOff = false;
        for (int i = 0; i < 4; i++)
        {
            if ((i == 1 && !hasGen2) || (i == 3 && !isBiRail))
                continue;
            if (_rows[i].CollinearCheck.Enabled && _rows[i].CollinearCheck.Checked != true)
                anyOff = true;
        }

        _suppressEvents = true;
        try
        {
            for (int i = 0; i < 4; i++)
            {
                if ((i == 1 && !hasGen2) || (i == 3 && !isBiRail))
                    continue;
                if (_rows[i].CollinearCheck.Enabled)
                    _rows[i].CollinearCheck.Checked = anyOff;
            }
        }
        finally
        {
            _suppressEvents = false;
        }

        EmitChanged();
    }

    private void OnBatchToggleRebuild()
    {
        FlushPendingStepperCommit();
        bool hasGen2 = _genCountDrop.SelectedIndex == 1;
        bool isBiRail = _railCountDrop.SelectedIndex == 1;

        bool anyOff = false;
        for (int i = 0; i < 4; i++)
        {
            if ((i == 1 && !hasGen2) || (i == 3 && !isBiRail))
                continue;
            if (_rows[i].RebuildCheck.Checked != true)
                anyOff = true;
        }

        _suppressEvents = true;
        try
        {
            for (int i = 0; i < 4; i++)
            {
                if ((i == 1 && !hasGen2) || (i == 3 && !isBiRail))
                    continue;
                _rows[i].RebuildCheck.Checked = anyOff;
            }
            UpdateConditionalVisibility();
        }
        finally
        {
            _suppressEvents = false;
        }

        EmitChanged();
    }

    private static DropDown CreateBoundaryContinuityDrop(bool hasSurface) => hasSurface
        ? ControlWindowPrimitives.CreateCompactDropDown("Free", "G0", "G1", "G2")
        : ControlWindowPrimitives.CreateCompactDropDown("Free", "G0");

    private static Control MakeClickableHeader(string text, int width, string toolTip, Action onClick)
    {
        var lbl = new Label
        {
            Text = text,
            Font = ControlWindowPrimitives.DiagFont,
            TextColor = Color.FromArgb(45, 130, 210),
            Width = width,
            TextAlignment = TextAlignment.Center,
            VerticalAlignment = VerticalAlignment.Center,
            ToolTip = toolTip,
            Cursor = Cursors.Pointer
        };
        lbl.MouseDown += (_, e) =>
        {
            if (e.Buttons == MouseButtons.Primary)
            {
                e.Handled = true;
                onClick();
            }
        };
        return lbl;
    }

    private static Control WrapCentered(Control control, int width) => new Panel
    {
        Width = width,
        Content = new TableLayout
        {
            Rows =
            {
                new TableRow(
                    new TableCell(null, true),
                    new TableCell(control, false),
                    new TableCell(null, true))
            }
        }
    };

    protected override void OnClosed(EventArgs e)
    {
        _stepperCommitTimer.Stop();
        _stepperCommitTimer.Dispose();
        _sliderSettleGuard.Dispose();
        base.OnClosed(e);
    }
}
