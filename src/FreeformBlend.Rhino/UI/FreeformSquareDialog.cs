using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Square;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Modeless Alias-style Square Control Window built on <see cref="AliasControlFormBase"/>
/// and <see cref="ControlWindowPrimitives"/>.
/// Hosts the 4-edge Continuity/Collinear/Rebuild table, 1-3 &amp; 2-4 Boundary Blend and Fairing sliders,
/// Explicit Control surface structure, Control Options, live diagnostics, and Undo/Redo/Reset/OK/Cancel bar.
/// </summary>
public sealed class FreeformSquareDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 342;
    private const int BaseClientHeight = 520;

    private static readonly string[] EdgeRowTitles = ["1 (S)", "2 (E)", "3 (N)", "4 (W)"];

    private sealed class EdgeRowControls
    {
        public required Label EdgeLabel { get; init; }
        public required DropDown ContinuityDrop { get; init; }
        public required CheckBox CollinearCheck { get; init; }
        public required CheckBox RebuildCheck { get; init; }
        public required Label StatusBadge { get; init; }
    }

    private readonly EdgeRowControls[] _edgeRows = new EdgeRowControls[4];
    private readonly bool[] _edgeHasSurface = new bool[4];
    private readonly SliderSettleGuard _sliderSettleGuard;

    private SquareDefinition _definition;
    private bool _suppressEvents;
    private bool _preSelectionMode;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _okBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;

        if (active)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Step 1/4: Select Boundary 1 edge(s) or curve(s)";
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

    public void UpdateEdgeCapabilities(bool[] edgeHasSurface)
    {
        if (edgeHasSurface is null)
            return;

        bool prevSuppress = _suppressEvents;
        _suppressEvents = true;
        try
        {
            for (int i = 0; i < 4 && i < edgeHasSurface.Length; i++)
            {
                _edgeHasSurface[i] = edgeHasSurface[i];
                var dd = _edgeRows[i].ContinuityDrop;
                dd.Items.Clear();
                dd.Items.Add("Free");
                dd.Items.Add("G0");
                if (_edgeHasSurface[i])
                {
                    dd.Items.Add("G1");
                    dd.Items.Add("G2");
                }
                dd.ToolTip = _edgeHasSurface[i]
                    ? $"Edge {i + 1} continuity order"
                    : $"Edge {i + 1} has no support surface (G1/G2 unavailable)";
            }
        }
        finally
        {
            _suppressEvents = prevSuppress;
        }
    }

    public SquareDefinition GetCurrentDefinitionSnapshot()
    {
        SyncDefinitionFromControls();
        return _definition.Clone();
    }

    // Boundary Blend & Fairing
    private readonly DropDown _blendTypeDrop = ControlWindowPrimitives.CreateCompactDropDown("Linear", "Cubic");
    private readonly Slider _blend13Slider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 10);
    private readonly NumericStepper _blend13Num = ControlWindowPrimitives.CreateStepper(0.00, 1.00, 0.01, 2, 56, "Alias 1-3 Boundary Blend (0.50 = symmetric)");
    private readonly Slider _blend24Slider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 10);
    private readonly NumericStepper _blend24Num = ControlWindowPrimitives.CreateStepper(0.00, 1.00, 0.01, 2, 56, "Alias 2-4 Boundary Blend (0.50 = symmetric)");
    private readonly Panel _cubicInfluencePanel = new();
    private readonly Slider _influence13Slider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 10);
    private readonly NumericStepper _influence13Num = ControlWindowPrimitives.CreateStepper(0.00, 1.00, 0.01, 2, 56, "Influence of Edges 1 & 3 on Cubic interior blend (0.0 = none, 1.0 = full)");
    private readonly Slider _influence24Slider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 10);
    private readonly NumericStepper _influence24Num = ControlWindowPrimitives.CreateStepper(0.00, 1.00, 0.01, 2, 56, "Influence of Edges 2 & 4 on Cubic interior blend (0.0 = none, 1.0 = full)");
    private readonly Slider _fairingSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 1000, 100);
    private readonly NumericStepper _fairingNum = ControlWindowPrimitives.CreateStepper(0.000, 1.000, 0.01, 3, 56, "Thin-plate control-net fairing weight");

    // Surface Structure & Auto Continuity Options
    private readonly CheckBox _explicitControlCheck = ControlWindowPrimitives.CreateCheckBox(
        "Explicit Control",
        "Keep explicit U/V degree and span counts (OFF = auto-resolve structure from boundaries)");
    private readonly NumericStepper _uDegreeNum = ControlWindowPrimitives.CreateStepper(1, 9, 1, 0, 44, "U Degree (1..9)");
    private readonly NumericStepper _uSpansNum = ControlWindowPrimitives.CreateStepper(1, 32, 1, 0, 44, "U Spans (1..32)");
    private readonly NumericStepper _vDegreeNum = ControlWindowPrimitives.CreateStepper(1, 9, 1, 0, 44, "V Degree (1..9)");
    private readonly NumericStepper _vSpansNum = ControlWindowPrimitives.CreateStepper(1, 32, 1, 0, 44, "V Spans (1..32)");
    private readonly Panel _autoContinuityPanel = new();
    private readonly Slider _maxNewSpansSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 20, 5);
    private readonly NumericStepper _maxNewSpansNum = ControlWindowPrimitives.CreateStepper(
        0, 20, 1, 0, 44,
        "Maximum new spans inserted per axis during Auto refinement (0..20)");
    private readonly CheckBox _insertAtMidpointCheck = ControlWindowPrimitives.CreateCheckBox(
        "Insert at Midpoint",
        "Insert new knots at the midpoint of the worst-error span (OFF = insert at exact worst error location)");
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
        "Draw real-time 4-edge continuity deviation combs in the viewport");
    private readonly Slider _combScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _combScaleNum = ControlWindowPrimitives.CreateStepper(0.0, 10.0, 0.5, 1, 52, "0.0 = Auto-scale; >0 = manual comb scale");
    private readonly CheckBox _showCvHullCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show CV Hull",
        "Display the Square surface control polygon and CVs");
    private readonly CheckBox _showLabelsCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Labels",
        "Display clickable 1..4 edge continuity pill tags in the viewport");
    private readonly CheckBox _createHistoryCheck = ControlWindowPrimitives.CreateCheckBox(
        "Create History",
        "Automatically update the Square surface when parent boundaries change");
    private readonly DropDown _g2MetricDrop = ControlWindowPrimitives.CreateCompactDropDown("Alias (0-1)", "Rel %");

    // Pinned Footer
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo Square parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo Square parameter change (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Reset", 52, "Reset Square parameters to defaults");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel and close without creating/modifying surface (Esc)");
    private readonly Button _okBtn = ControlWindowPrimitives.CreateButton("OK", 54, "Commit Square surface (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<SquareDefinition>? ParametersChanged;
    public event Action<SquareDefinition>? SliderDragging;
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

    public FreeformSquareDialog(SquareDefinition initialDefinition, bool[] edgeHasSurface, bool isEditMode)
    {
        _definition = initialDefinition.Clone();
        for (int i = 0; i < 4; i++)
            _edgeHasSurface[i] = edgeHasSurface is not null && i < edgeHasSurface.Length && edgeHasSurface[i];

        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);

        var edgeColors = MultiBoundaryPreviewConduit.DefaultBoundaryColors;
        for (int i = 0; i < 4; i++)
        {
            var sysCol = edgeColors[i % edgeColors.Length];
            var etoCol = Color.FromArgb(sysCol.R, sysCol.G, sysCol.B);
            var contDrop = _edgeHasSurface[i]
                ? ControlWindowPrimitives.CreateCompactDropDown("Free", "G0", "G1", "G2")
                : ControlWindowPrimitives.CreateCompactDropDown("Free", "G0");
            contDrop.Width = 68;
            contDrop.ToolTip = _edgeHasSurface[i]
                ? $"Edge {i + 1} continuity order"
                : $"Edge {i + 1} has no support surface (G1/G2 unavailable)";

            _edgeRows[i] = new EdgeRowControls
            {
                EdgeLabel = new Label
                {
                    Text = EdgeRowTitles[i],
                    Font = ControlWindowPrimitives.BoldFont,
                    TextColor = etoCol,
                    Width = 42,
                    VerticalAlignment = VerticalAlignment.Center
                },
                ContinuityDrop = contDrop,
                CollinearCheck = ControlWindowPrimitives.CreateCheckBox("", $"Align interior CVs along adjacent edges at Edge {i + 1}"),
                RebuildCheck = ControlWindowPrimitives.CreateCheckBox("", $"Rebuild Edge {i + 1} boundary curve instead of preserving exact input spans"),
                StatusBadge = new Label
                {
                    Text = "—",
                    Font = ControlWindowPrimitives.BoldFont,
                    Width = 42,
                    TextAlignment = TextAlignment.Right,
                    VerticalAlignment = VerticalAlignment.Center
                }
            };
        }

        _blendTypeDrop.ToolTip = "Interior blending law: Linear (Coons-Gordon) or Cubic (Coons-Hermite)";

        _allDropDowns =
        [
            _edgeRows[0].ContinuityDrop,
            _edgeRows[1].ContinuityDrop,
            _edgeRows[2].ContinuityDrop,
            _edgeRows[3].ContinuityDrop,
            _blendTypeDrop,
            _continuityCheckDrop,
            _g2MetricDrop
        ];

        _allSteppers =
        [
            _blend13Num, _blend24Num, _influence13Num, _influence24Num, _fairingNum,
            _uDegreeNum, _uSpansNum, _vDegreeNum, _vSpansNum,
            _maxNewSpansNum,
            _combScaleNum
        ];

        _allSpaceControls =
        [
            _edgeRows[0].CollinearCheck, _edgeRows[0].RebuildCheck,
            _edgeRows[1].CollinearCheck, _edgeRows[1].RebuildCheck,
            _edgeRows[2].CollinearCheck, _edgeRows[2].RebuildCheck,
            _edgeRows[3].CollinearCheck, _edgeRows[3].RebuildCheck,
            _explicitControlCheck, _insertAtMidpointCheck,
            _showDeviationCombCheck, _showCvHullCheck, _showLabelsCheck, _createHistoryCheck
        ];

        _allButtons = [_undoBtn, _redoBtn, _resetBtn, _cancelBtn, _okBtn];

        Title = isEditMode ? "Freeform Square (Edit)" : "Freeform Square Control";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;
        _okBtn.Text = isEditMode ? "Update" : "OK";

        BuildLayout();
        WireEvents();
        SyncFromDefinition(_definition);
        ApplyAdaptiveSizeAndLocation("Square", BaseClientWidth, BaseClientHeight);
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

        // 1. Boundary Continuity Table
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Boundary Continuity"));
        var contTable = new TableLayout
        {
            Spacing = new Size(4, 3)
        };
        contTable.Rows.Add(new TableRow(
            new TableCell(ControlWindowPrimitives.MakeCenteredMutedLabel("Edge", 42), false),
            new TableCell(MakeClickableHeader("Continuity", 68, "Click to cycle all 4 edges (G0 -> G1 -> G2 -> G0)", OnBatchCycleContinuity), false),
            new TableCell(MakeClickableHeader("Collinear", 52, "Click to toggle Collinear on all eligible G1/G2 edges", OnBatchToggleCollinear), false),
            new TableCell(MakeClickableHeader("Rebuild", 46, "Click to toggle Rebuild on all 4 edges", OnBatchToggleRebuild), false),
            new TableCell(ControlWindowPrimitives.MakeCenteredMutedLabel("Status", 42), true)));

        for (int i = 0; i < 4; i++)
        {
            var row = _edgeRows[i];
            contTable.Rows.Add(new TableRow(
                new TableCell(row.EdgeLabel, false),
                new TableCell(row.ContinuityDrop, false),
                new TableCell(WrapCentered(row.CollinearCheck), false),
                new TableCell(WrapCentered(row.RebuildCheck), false),
                new TableCell(row.StatusBadge, true)));
        }
        bodyStack.Items.Add(contTable);

        // 2. Boundary Blend & Fairing
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Boundary Blend & Fairing"));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Blend Type", _blendTypeDrop, 60));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSliderRow("1-3 Blend", _blend13Slider, _blend13Num, 60));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSliderRow("2-4 Blend", _blend24Slider, _blend24Num, 60));
        _cubicInfluencePanel.Content = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 3,
            Items =
            {
                ControlWindowPrimitives.MakeSliderRow("1-3 Infl.", _influence13Slider, _influence13Num, 60),
                ControlWindowPrimitives.MakeSliderRow("2-4 Infl.", _influence24Slider, _influence24Num, 60)
            }
        };
        bodyStack.Items.Add(_cubicInfluencePanel);
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Fairing", _fairingSlider, _fairingNum, 60));

        // 3. Surface Structure
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Surface Structure"));
        bodyStack.Items.Add(_explicitControlCheck);
        bodyStack.Items.Add(new TableLayout
        {
            Spacing = new Size(4, 3),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("U Deg", 40), false),
                    new TableCell(_uDegreeNum, false),
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("U Spans", 48), false),
                    new TableCell(_uSpansNum, false),
                    new TableCell(null, true)),
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("V Deg", 40), false),
                    new TableCell(_vDegreeNum, false),
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("V Spans", 48), false),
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
                ControlWindowPrimitives.MakeSliderRow("Max Spans", _maxNewSpansSlider, _maxNewSpansNum, 60),
                _insertAtMidpointCheck
            }
        };
        bodyStack.Items.Add(_autoContinuityPanel);
        bodyStack.Items.Add(_resolvedStructureLabel);

        // 4. Control Options
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSectionHeader("Control Options"));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("Check", _continuityCheckDrop, 60));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_showDeviationCombCheck, _showCvHullCheck));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeSliderRow("Comb Scale", _combScaleSlider, _combScaleNum, 60));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeCheckPairRow(_showLabelsCheck, _createHistoryCheck));
        bodyStack.Items.Add(ControlWindowPrimitives.MakeLabeledRow("G2 Metric", _g2MetricDrop, 60));

        var scroll = ControlWindowPrimitives.CreateVerticalScrollable(bodyStack);

        // Pinned Footer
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
                    new TableCell(_okBtn, false))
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
                new TableRow(new TableCell(scroll, true)) { ScaleHeight = true },
                new TableRow(new TableCell(footer, true)) { ScaleHeight = false }
            }
        };
    }

    private void WireEvents()
    {
        for (int i = 0; i < 4; i++)
        {
            int idx = i;
            _edgeRows[idx].ContinuityDrop.SelectedIndexChanged += (_, _) =>
            {
                if (_suppressEvents) return;
                UpdateEnableStates();
                EmitChanged();
            };
            _edgeRows[idx].CollinearCheck.CheckedChanged += (_, _) => EmitChanged();
            _edgeRows[idx].RebuildCheck.CheckedChanged += (_, _) => EmitChanged();
        }

        _blendTypeDrop.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateEnableStates();
            EmitChanged();
        };
        WireSliderAndStepper(_blend13Slider, _blend13Num, 100.0);
        WireSliderAndStepper(_blend24Slider, _blend24Num, 100.0);
        WireSliderAndStepper(_influence13Slider, _influence13Num, 100.0);
        WireSliderAndStepper(_influence24Slider, _influence24Num, 100.0);
        WireSliderAndStepper(_fairingSlider, _fairingNum, 1000.0);
        WireSliderAndStepper(_maxNewSpansSlider, _maxNewSpansNum, 1.0);
        WireSliderAndStepper(_combScaleSlider, _combScaleNum, 10.0);

        _explicitControlCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateEnableStates();
            EmitChanged();
        };

        _uDegreeNum.ValueChanged += (_, _) => EmitChanged();
        _uSpansNum.ValueChanged += (_, _) => EmitChanged();
        _vDegreeNum.ValueChanged += (_, _) => EmitChanged();
        _vSpansNum.ValueChanged += (_, _) => EmitChanged();
        _insertAtMidpointCheck.CheckedChanged += (_, _) => EmitChanged();

        _continuityCheckDrop.SelectedIndexChanged += (_, _) => EmitChanged();
        _showDeviationCombCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            UpdateEnableStates();
            EmitChanged();
        };
        _showCvHullCheck.CheckedChanged += (_, _) => EmitChanged();
        _showLabelsCheck.CheckedChanged += (_, _) => EmitChanged();
        _createHistoryCheck.CheckedChanged += (_, _) => EmitChanged();
        _g2MetricDrop.SelectedIndexChanged += (_, _) => EmitChanged();

        _undoBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); UndoRequested?.Invoke(); };
        _redoBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); RedoRequested?.Invoke(); };
        _resetBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); ResetRequested?.Invoke(); };
        _cancelBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); CancelRequested?.Invoke(); };
        _okBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); CommitRequested?.Invoke(); };

        AttachStandardShortcuts(
            onUndo: () => UndoRequested?.Invoke(),
            onRedo: () => RedoRequested?.Invoke(),
            onCancel: () => CancelRequested?.Invoke(),
            onConfirm: () => { if (!_preSelectionMode) CommitRequested?.Invoke(); },
            beforeInvoke: () => _sliderSettleGuard.Stop());

        Closed += (_, _) => _sliderSettleGuard.Dispose();
    }

    private void WireSliderAndStepper(Slider slider, NumericStepper stepper, double scale)
    {
        slider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _suppressEvents = true;
            stepper.Value = System.Math.Clamp(slider.Value / scale, stepper.MinValue, stepper.MaxValue);
            _suppressEvents = false;

            _sliderSettleGuard.NotifyDragTick();
            SyncDefinitionFromControls();
            SliderDragging?.Invoke(_definition.Clone());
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

    private void CompleteSliderDrag()
    {
        SliderDragCompleted?.Invoke();
    }

    public void SyncFromDefinition(SquareDefinition def, bool[]? edgeHasSurface = null)
    {
        _definition = def.Clone();
        if (edgeHasSurface is not null)
        {
            for (int i = 0; i < 4 && i < edgeHasSurface.Length; i++)
                _edgeHasSurface[i] = edgeHasSurface[i];
        }

        _suppressEvents = true;
        try
        {
            var p = _definition.Parameters;
            for (int i = 0; i < 4; i++)
            {
                var edge = p.GetEdge(i);
                var eff = SquareParameters.ResolveEffectiveContinuity(edge.Continuity, _edgeHasSurface[i]);
                int maxIdx = _edgeRows[i].ContinuityDrop.Items.Count - 1;
                _edgeRows[i].ContinuityDrop.SelectedIndex = System.Math.Clamp((int)eff, 0, maxIdx);
                _edgeRows[i].CollinearCheck.Checked = edge.Collinear;
                _edgeRows[i].RebuildCheck.Checked = edge.Rebuild;
            }

            _blendTypeDrop.SelectedIndex = System.Math.Clamp((int)p.BlendType, 0, 1);
            SetSliderAndStepper(_blend13Slider, _blend13Num, p.Blend13, 100.0);
            SetSliderAndStepper(_blend24Slider, _blend24Num, p.Blend24, 100.0);
            SetSliderAndStepper(_influence13Slider, _influence13Num, p.Influence13, 100.0);
            SetSliderAndStepper(_influence24Slider, _influence24Num, p.Influence24, 100.0);
            SetSliderAndStepper(_fairingSlider, _fairingNum, p.FairingWeight, 1000.0);

            _explicitControlCheck.Checked = p.ExplicitControl;
            _uDegreeNum.Value = System.Math.Clamp(p.UDegree, 1, 9);
            _uSpansNum.Value = System.Math.Clamp(p.USpans, 1, 32);
            _vDegreeNum.Value = System.Math.Clamp(p.VDegree, 1, 9);
            _vSpansNum.Value = System.Math.Clamp(p.VSpans, 1, 32);
            SetSliderAndStepper(_maxNewSpansSlider, _maxNewSpansNum, p.MaxNewSpans, 1.0);
            _insertAtMidpointCheck.Checked = p.InsertAtMidpoint;

            int checkIdx = System.Math.Clamp((int)p.ContinuityCheck, 0, _continuityCheckDrop.Items.Count - 1);
            _continuityCheckDrop.SelectedIndex = checkIdx;
            _showDeviationCombCheck.Checked = _definition.ShowDeviationComb;
            SetSliderAndStepper(_combScaleSlider, _combScaleNum, _definition.CombScale, 10.0);
            _showCvHullCheck.Checked = _definition.ShowControlPolygon;
            _showLabelsCheck.Checked = _definition.ShowContinuityLabels;
            _createHistoryCheck.Checked = _definition.AutoUpdateHistory;
            _g2MetricDrop.SelectedIndex = System.Math.Clamp((int)_definition.G2Metric, 0, 1);

            UpdateEnableStates();
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    private void UpdateEnableStates()
    {
        for (int i = 0; i < 4; i++)
        {
            var cont = (SquareEdgeContinuity)System.Math.Clamp(_edgeRows[i].ContinuityDrop.SelectedIndex, 0, 3);
            var eff = SquareParameters.ResolveEffectiveContinuity(cont, _edgeHasSurface[i]);
            _edgeRows[i].CollinearCheck.Enabled = eff >= SquareEdgeContinuity.G1;
            _edgeRows[i].RebuildCheck.Enabled = eff != SquareEdgeContinuity.Free;
        }

        _cubicInfluencePanel.Visible = _blendTypeDrop.SelectedIndex == (int)SquareBlendType.Cubic;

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

    public void UpdateUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    public void UpdateDiagnostics(
        SquareSolveResult? result,
        string? error,
        bool[] edgeHasSurface,
        double modelAbsoluteTolerance)
    {
        if (result is null || !result.Success || result.Surface is null)
        {
            _statusLabel.Text = "Square solve failed";
            _resolvedStructureLabel.Text = "Structure: —";
            _diagnosticsLabel.Text = error ?? result?.ErrorMessage ?? "Unable to solve Square surface.";
            for (int i = 0; i < 4; i++)
            {
                _edgeRows[i].StatusBadge.Text = "✗";
                _edgeRows[i].StatusBadge.TextColor = Color.FromArgb(220, 60, 50);
                _edgeRows[i].StatusBadge.ToolTip = error ?? "Solve failed";
            }
            return;
        }

        var srf = result.Surface;
        string modeTag = _definition.Parameters.ExplicitControl ? "[Explicit]" : "[Auto]";
        _statusLabel.Text =
            $"{modeTag} U: Deg {srf.UDegree}/{srf.USpans}sp · V: Deg {srf.VDegree}/{srf.VSpans}sp ({srf.UCount}×{srf.VCount} CVs)";
        _resolvedStructureLabel.Text = _definition.Parameters.ExplicitControl
            ? $"Active: {srf.UCount}×{srf.VCount} CVs"
            : $"Auto resolved: U Deg {result.EffectiveUDegree}/{result.EffectiveUSpans}sp · V Deg {result.EffectiveVDegree}/{result.EffectiveVSpans}sp";

        double maxG0 = 0.0;
        double maxG1 = 0.0;
        double maxG2Alias = 0.0;
        double maxG2Rel = 0.0;
        bool anyG0 = false;
        bool anyG1 = false;
        bool anyG2 = false;
        bool allG2Ok = true;
        double g0Tol = System.Math.Max(modelAbsoluteTolerance, 1e-6);

        for (int i = 0; i < 4; i++)
        {
            bool hasSurf = i < edgeHasSurface.Length && edgeHasSurface[i];
            var req = _definition.Parameters.GetEdge(i).Continuity;
            var eff = SquareParameters.ResolveEffectiveContinuity(req, hasSurf);
            var m = result.GetEdgeMetrics(i);
            var badge = _edgeRows[i].StatusBadge;

            if (eff == SquareEdgeContinuity.Free)
            {
                badge.Text = "Free";
                badge.TextColor = ControlWindowPrimitives.MutedTextColor;
                badge.ToolTip = $"Edge {i + 1}: Free boundary";
                continue;
            }

            anyG0 = true;
            maxG0 = System.Math.Max(maxG0, m.MaxPositionError);
            if (eff >= SquareEdgeContinuity.G1 && hasSurf)
            {
                anyG1 = true;
                maxG1 = System.Math.Max(maxG1, m.MaxTangentAngleDeg);
            }
            if (eff >= SquareEdgeContinuity.G2 && hasSurf)
            {
                anyG2 = true;
                maxG2Alias = System.Math.Max(maxG2Alias, m.MaxCurvatureAliasError);
                maxG2Rel = System.Math.Max(maxG2Rel, m.MaxCurvatureRelativeError);
                bool edgeG2Ok = m.MaxCurvatureAbsoluteError <= 1e-5 ||
                    (_definition.G2Metric == G2MetricMode.AliasNormalized
                        ? m.MaxCurvatureAliasError <= 0.05
                        : m.MaxCurvatureRelativeError <= 0.02);
                if (!edgeG2Ok)
                    allG2Ok = false;
            }

            bool ok = Interaction.SquareDisplayConduit.EvaluateEdgePass(eff, hasSurf, m, _definition.G2Metric, modelAbsoluteTolerance);
            string contShort = eff switch
            {
                SquareEdgeContinuity.G0 => "G0",
                SquareEdgeContinuity.G1 => "G1",
                SquareEdgeContinuity.G2 => "G2",
                _ => "—"
            };
            badge.Text = $"{contShort} {(ok ? "✓" : "✗")}";
            badge.TextColor = ok ? Color.FromArgb(40, 175, 85) : Color.FromArgb(220, 60, 50);

            string g2Str = _definition.G2Metric == G2MetricMode.AliasNormalized
                ? $"{m.MaxCurvatureAliasError:F3}"
                : $"{m.MaxCurvatureRelativeError * 100.0:F1}%";
            badge.ToolTip = $"Edge {i + 1} ({contShort}): G0={m.MaxPositionError:F4}, G1={m.MaxTangentAngleDeg:F3}°, G2={g2Str}";
        }

        var parts = new List<string>(3);
        if (anyG0)
            parts.Add($"G0: {maxG0:F4} {(maxG0 <= g0Tol ? "✓" : "✗")}");
        if (anyG1)
            parts.Add($"G1: {maxG1:F3}° {(maxG1 <= 0.1 ? "✓" : "✗")}");
        if (anyG2)
        {
            string g2Text = _definition.G2Metric == G2MetricMode.AliasNormalized
                ? $"{maxG2Alias:F3}"
                : $"{maxG2Rel * 100.0:F1}%";
            parts.Add($"G2: {g2Text} {(allG2Ok ? "✓" : "✗")}");
        }

        string diagLine = parts.Count > 0 ? string.Join(" | ", parts) : "All boundaries Free";
        if (result.Warnings is { Count: > 0 })
        {
            string primaryWarning = result.Warnings[0];
            for (int i = 0; i < result.Warnings.Count; i++)
            {
                if (result.Warnings[i].Contains("Max. New Spans", StringComparison.OrdinalIgnoreCase))
                {
                    primaryWarning = result.Warnings[i];
                    break;
                }
            }
            _diagnosticsLabel.Text = $"{diagLine}\n⚠ {primaryWarning}";
            _diagnosticsLabel.ToolTip = string.Join("\n", result.Warnings);
        }
        else
        {
            _diagnosticsLabel.Text = diagLine;
            _diagnosticsLabel.ToolTip = string.Empty;
        }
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
        var p = _definition.Parameters;
        for (int i = 0; i < 4; i++)
        {
            var rawCont = (SquareEdgeContinuity)System.Math.Clamp(_edgeRows[i].ContinuityDrop.SelectedIndex, 0, 3);
            var effCont = SquareParameters.ResolveEffectiveContinuity(rawCont, _edgeHasSurface[i]);
            p = p.WithEdge(i, new SquareEdgeSettings
            {
                Continuity = effCont,
                Collinear = _edgeRows[i].CollinearCheck.Checked == true,
                Rebuild = _edgeRows[i].RebuildCheck.Checked == true
            });
        }

        p = p with
        {
            BlendType = (SquareBlendType)System.Math.Clamp(_blendTypeDrop.SelectedIndex, 0, 1),
            Blend13 = System.Math.Clamp(_blend13Num.Value, 0.0, 1.0),
            Blend24 = System.Math.Clamp(_blend24Num.Value, 0.0, 1.0),
            Influence13 = System.Math.Clamp(_influence13Num.Value, 0.0, 1.0),
            Influence24 = System.Math.Clamp(_influence24Num.Value, 0.0, 1.0),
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

        _definition.Parameters = p;
        _definition.ShowDeviationComb = _showDeviationCombCheck.Checked == true;
        _definition.CombScale = System.Math.Clamp(_combScaleNum.Value, 0.0, 10.0);
        _definition.ShowControlPolygon = _showCvHullCheck.Checked == true;
        _definition.ShowContinuityLabels = _showLabelsCheck.Checked == true;
        _definition.AutoUpdateHistory = _createHistoryCheck.Checked == true;
        _definition.G2Metric = (G2MetricMode)System.Math.Clamp(_g2MetricDrop.SelectedIndex, 0, 1);
    }

    private void OnBatchCycleContinuity()
    {
        if (_suppressEvents)
            return;

        bool anySurface = false;
        bool hasFree = false;
        SquareEdgeContinuity? uniformSurfaceCont = null;
        bool surfaceMixed = false;

        for (int i = 0; i < 4; i++)
        {
            var raw = (SquareEdgeContinuity)System.Math.Clamp(_edgeRows[i].ContinuityDrop.SelectedIndex, 0, 3);
            var eff = SquareParameters.ResolveEffectiveContinuity(raw, _edgeHasSurface[i]);
            if (eff == SquareEdgeContinuity.Free)
                hasFree = true;

            if (_edgeHasSurface[i])
            {
                anySurface = true;
                if (!uniformSurfaceCont.HasValue)
                    uniformSurfaceCont = eff;
                else if (uniformSurfaceCont.Value != eff)
                    surfaceMixed = true;
            }
        }

        SquareEdgeContinuity nextSurfaceCont;
        if (!anySurface)
        {
            nextSurfaceCont = SquareEdgeContinuity.G0;
        }
        else if (hasFree || surfaceMixed || !uniformSurfaceCont.HasValue)
        {
            nextSurfaceCont = SquareEdgeContinuity.G2;
        }
        else
        {
            nextSurfaceCont = uniformSurfaceCont.Value switch
            {
                SquareEdgeContinuity.G0 => SquareEdgeContinuity.G1,
                SquareEdgeContinuity.G1 => SquareEdgeContinuity.G2,
                _ => SquareEdgeContinuity.G0
            };
        }

        _suppressEvents = true;
        try
        {
            for (int i = 0; i < 4; i++)
            {
                var target = _edgeHasSurface[i] ? nextSurfaceCont : SquareEdgeContinuity.G0;
                int maxIdx = _edgeRows[i].ContinuityDrop.Items.Count - 1;
                _edgeRows[i].ContinuityDrop.SelectedIndex = System.Math.Clamp((int)target, 0, maxIdx);
            }
            UpdateEnableStates();
        }
        finally
        {
            _suppressEvents = false;
        }

        EmitChanged();
    }

    private void OnBatchToggleCollinear()
    {
        if (_suppressEvents)
            return;

        bool anyEligible = false;
        bool anyOff = false;
        for (int i = 0; i < 4; i++)
        {
            if (!_edgeHasSurface[i])
                continue;
            var raw = (SquareEdgeContinuity)System.Math.Clamp(_edgeRows[i].ContinuityDrop.SelectedIndex, 0, 3);
            if (raw < SquareEdgeContinuity.G1)
                continue;

            anyEligible = true;
            if (_edgeRows[i].CollinearCheck.Checked != true)
                anyOff = true;
        }

        if (!anyEligible)
            return;

        _suppressEvents = true;
        try
        {
            for (int i = 0; i < 4; i++)
            {
                if (!_edgeHasSurface[i])
                    continue;
                var raw = (SquareEdgeContinuity)System.Math.Clamp(_edgeRows[i].ContinuityDrop.SelectedIndex, 0, 3);
                if (raw >= SquareEdgeContinuity.G1)
                    _edgeRows[i].CollinearCheck.Checked = anyOff;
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
        if (_suppressEvents)
            return;

        bool anyOff = false;
        for (int i = 0; i < 4; i++)
        {
            if (_edgeRows[i].RebuildCheck.Checked != true)
            {
                anyOff = true;
                break;
            }
        }

        _suppressEvents = true;
        try
        {
            for (int i = 0; i < 4; i++)
                _edgeRows[i].RebuildCheck.Checked = anyOff;
        }
        finally
        {
            _suppressEvents = false;
        }

        EmitChanged();
    }

    private static Label MakeClickableHeader(string text, int width, string toolTip, Action onClick)
    {
        var hoverColor = Color.FromArgb(65, 165, 245);
        var lbl = new Label
        {
            Text = text,
            Font = ControlWindowPrimitives.UiFont,
            Width = width,
            Wrap = WrapMode.None,
            TextColor = ControlWindowPrimitives.MutedTextColor,
            TextAlignment = TextAlignment.Center,
            VerticalAlignment = VerticalAlignment.Center,
            ToolTip = toolTip,
            Cursor = Cursors.Pointer
        };

        lbl.MouseEnter += (_, _) => lbl.TextColor = hoverColor;
        lbl.MouseLeave += (_, _) => lbl.TextColor = ControlWindowPrimitives.MutedTextColor;
        lbl.MouseDown += (_, e) =>
        {
            if (e.Buttons != MouseButtons.Primary)
                return;
            e.Handled = true;
            onClick();
        };

        return lbl;
    }

    private static Control WrapCentered(Control control) => new TableLayout
    {
        Rows =
        {
            new TableRow(
                new TableCell(null, true),
                new TableCell(control, false),
                new TableCell(null, true))
        }
    };

    private static void SetSliderAndStepper(Slider slider, NumericStepper stepper, double value, double scale)
    {
        double clamped = System.Math.Clamp(value, stepper.MinValue, stepper.MaxValue);
        stepper.Value = clamped;
        slider.Value = (int)System.Math.Clamp(System.Math.Round(clamped * scale), slider.MinValue, slider.MaxValue);
    }
}
