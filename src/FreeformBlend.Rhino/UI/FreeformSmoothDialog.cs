using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Smooth;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact modeless Alias-style Control Window for Freeform Smooth.
/// Provides deterministic step-based smoothing with live parameter adjustment and
/// 500ms debounced numeric stepper commits.
/// </summary>
public sealed class FreeformSmoothDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 324;
    private const int BaseClientHeight = 440;
    private const int LabelWidth = 104;

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private SmoothParameters _parameters;
    private readonly UITimer _stepperCommitTimer;
    private readonly SliderSettleGuard _sliderSettleGuard;
    private bool _stepperTypingActive;
    private bool _pendingStepperCommit;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _smoothBtn.Enabled = !active;
        _goBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;

        if (active)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select curve(s) or single-face surface(s), Enter to continue";
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
            _warningLabel.Visible = false;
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

    /// <summary>
    /// Flushes any pending debounced stepper edits immediately before launching, stepping, or committing.
    /// </summary>
    public void FlushPendingEdits()
    {
        if (_suppressEvents)
            return;

        _sliderSettleGuard.Stop();
        FlushPendingStepperCommit();
    }

    // --- Direction & Scope ---
    private readonly CheckBox _smoothUCheck = ControlWindowPrimitives.CreateCheckBox(
        "Smooth U",
        "Smooth along U direction (and standalone curves)");

    private readonly CheckBox _smoothVCheck = ControlWindowPrimitives.CreateCheckBox(
        "Smooth V",
        "Smooth along V direction on surfaces");

    private readonly DropDown _targetScopeDropDown = ControlWindowPrimitives.CreateCompactDropDown(
        "Whole Object", "Hull Rows");

    // --- Smoothing Factor ---
    private readonly Slider _factorSlider = ControlWindowPrimitives.CreateSmoothSlider(1, 100, 15);
    private readonly NumericStepper _factorNum = ControlWindowPrimitives.CreateStepper(
        SmoothParameters.MinSmoothingFactor,
        SmoothParameters.MaxSmoothingFactor,
        0.01,
        2,
        58,
        "Smoothing factor per step (0.01..1.00)");

    // --- Undo Blend ---
    private readonly Slider _undoSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 100);
    private readonly NumericStepper _undoNum = ControlWindowPrimitives.CreateStepper(
        SmoothParameters.MinUndo,
        SmoothParameters.MaxUndo,
        0.01,
        2,
        58,
        "Blend between original (0.00) and smoothed result (1.00)");

    // --- Boundary Controls ---
    private readonly CheckBox _fixedEdgesCheck = ControlWindowPrimitives.CreateCheckBox(
        "Fixed Edges",
        "Lock boundary CV rows on open curves and surfaces");

    private readonly DropDown _boundaryProtectionDropDown = ControlWindowPrimitives.CreateCompactDropDown(
        "G0 (1 row)", "G1 (2 rows)", "G2 (3 rows)");

    private readonly Slider _edgeInfluenceSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 0);
    private readonly NumericStepper _edgeInfluenceNum = ControlWindowPrimitives.CreateStepper(
        SmoothParameters.MinEdgeInfluence,
        SmoothParameters.MaxEdgeInfluence,
        0.01,
        2,
        58,
        "Influence of Coons-Gordon net from boundary edges (0.00..1.00)");

    // --- Control Options ---
    private readonly CheckBox _proxyDisplayCheck = ControlWindowPrimitives.CreateCheckBox(
        "Proxy Display",
        "Show green proxy of original unmodified geometry and CV hull");

    private readonly CheckBox _checkDeviationCheck = ControlWindowPrimitives.CreateCheckBox(
        "Check Deviation",
        "Measure and display maximum 3D deviation between original and smoothed geometry");

    private readonly CheckBox _keepOriginalsCheck = ControlWindowPrimitives.CreateCheckBox(
        "Keep Originals",
        "Keep original objects and create new smoothed copies on Go");

    // --- Diagnostics Footer ---
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont, Wrap = WrapMode.Word };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Label _warningLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = Color.FromArgb(220, 140, 30),
        Wrap = WrapMode.Word,
        Visible = false
    };

    // --- Bottom Buttons ---
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo change (Ctrl+Y)");
    private readonly Button _smoothBtn = ControlWindowPrimitives.CreateButton("Smooth", 62, "Execute 1 smoothing step");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Reset", 50, "Reset steps to 0 and Undo to 1.00");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 52, "Cancel without modifying original objects (Esc)");
    private readonly Button _goBtn = ControlWindowPrimitives.CreateButton("Go", 46, "Apply Smooth and close (Enter)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<SmoothParameters, bool>? ParametersChanged;
    public event Action? DragCompleted;
    public event Action? SmoothStepRequested;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? CancelRequested;
    public event Action? GoRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformSmoothDialog(SmoothParameters initialParameters)
    {
        Title = "Freeform Smooth";
        _parameters = initialParameters ?? SmoothParameters.Default;
        _stepperCommitTimer = new UITimer { Interval = 0.50 };
        _stepperCommitTimer.Elapsed += (_, _) => FlushPendingStepperCommit();
        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);

        _allDropDowns = [_targetScopeDropDown, _boundaryProtectionDropDown];
        _allSteppers = [_factorNum, _undoNum, _edgeInfluenceNum];
        _allSpaceControls = [_smoothUCheck, _smoothVCheck, _fixedEdgesCheck, _proxyDisplayCheck, _checkDeviationCheck, _keepOriginalsCheck];
        _allButtons = [_undoBtn, _redoBtn, _smoothBtn, _resetBtn, _cancelBtn, _goBtn];

        Content = BuildLayout();
        WireEvents();
        ApplyParametersToControls(_parameters);
        ApplyAdaptiveSizeAndLocation("SmoothDialog", BaseClientWidth, BaseClientHeight);
    }

    private Control BuildLayout()
    {
        var layout = new DynamicLayout { Spacing = new Size(4, 5), Padding = new Padding(4, 3, 4, 4) };

        layout.Add(ControlWindowPrimitives.MakeSectionHeader("Smooth"));

        layout.Add(new TableLayout
        {
            Spacing = new Size(8, 2),
            Rows =
            {
                new TableRow(
                    new TableCell(_smoothUCheck, true),
                    new TableCell(_smoothVCheck, true))
            }
        });

        layout.Add(BuildLabeledRow("Target Scope", _targetScopeDropDown));
        layout.Add(BuildSliderRow("Smoothing Factor", _factorSlider, _factorNum));
        layout.Add(BuildSliderRow("Undo", _undoSlider, _undoNum));

        layout.Add(ControlWindowPrimitives.CreateDivider());
        layout.Add(ControlWindowPrimitives.MakeSectionHeader("Boundary Protection"));
        layout.Add(_fixedEdgesCheck);
        layout.Add(BuildLabeledRow("Protection", _boundaryProtectionDropDown));
        layout.Add(BuildSliderRow("Edge Influence", _edgeInfluenceSlider, _edgeInfluenceNum));

        layout.Add(ControlWindowPrimitives.CreateDivider());
        layout.Add(ControlWindowPrimitives.MakeSectionHeader("Control Options"));
        layout.Add(new TableLayout
        {
            Spacing = new Size(8, 2),
            Rows =
            {
                new TableRow(
                    new TableCell(_proxyDisplayCheck, true),
                    new TableCell(_checkDeviationCheck, true)),
                new TableRow(
                    new TableCell(_keepOriginalsCheck, true),
                    new TableCell(new Panel(), true))
            }
        });

        layout.Add(ControlWindowPrimitives.CreateDivider());
        layout.Add(_statusLabel);
        layout.Add(_diagnosticsLabel);
        layout.Add(_warningLabel);

        layout.Add(null, yscale: true);
        layout.Add(ControlWindowPrimitives.CreateDivider());
        layout.Add(new TableLayout
        {
            Spacing = new Size(3, 0),
            Padding = new Padding(0, 2, 0, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_undoBtn, false),
                    new TableCell(_redoBtn, false),
                    new TableCell(new Panel(), true),
                    new TableCell(_smoothBtn, false),
                    new TableCell(_resetBtn, false),
                    new TableCell(_cancelBtn, false),
                    new TableCell(_goBtn, false))
            }
        });

        return layout;
    }

    private static Control BuildLabeledRow(string labelText, Control control) => new TableLayout
    {
        Spacing = new Size(4, 0),
        Rows =
        {
            new TableRow(
                new TableCell(ControlWindowPrimitives.MakeLeftLabel(labelText, LabelWidth), false),
                new TableCell(control, true))
        }
    };

    private static Control BuildSliderRow(string labelText, Slider slider, NumericStepper stepper) => new TableLayout
    {
        Spacing = new Size(4, 0),
        Rows =
        {
            new TableRow(
                new TableCell(ControlWindowPrimitives.MakeLeftLabel(labelText, LabelWidth), false),
                new TableCell(slider, true),
                new TableCell(stepper, false))
        }
    };

    private void WireEvents()
    {
        _smoothUCheck.CheckedChanged += (_, _) => OnControlChanged();
        _smoothVCheck.CheckedChanged += (_, _) => OnControlChanged();
        _targetScopeDropDown.SelectedIndexChanged += (_, _) => OnControlChanged();
        _fixedEdgesCheck.CheckedChanged += (_, _) => OnControlChanged();
        _boundaryProtectionDropDown.SelectedIndexChanged += (_, _) => OnControlChanged();
        _proxyDisplayCheck.CheckedChanged += (_, _) => OnControlChanged();
        _checkDeviationCheck.CheckedChanged += (_, _) => OnControlChanged();
        _keepOriginalsCheck.CheckedChanged += (_, _) => OnControlChanged();

        _factorSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents)
                return;
            _suppressEvents = true;
            _factorNum.Value = _factorSlider.Value / 100.0;
            _suppressEvents = false;
            _parameters = ReadParametersFromControls();
            ParametersChanged?.Invoke(_parameters, true);
            _sliderSettleGuard.NotifyDragTick();
        };
        _factorSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();

        _factorNum.ValueChanged += (_, _) => OnStepperValueChanged(_factorNum, _factorSlider,
            SmoothParameters.MinSmoothingFactor, SmoothParameters.MaxSmoothingFactor);

        _undoSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents)
                return;
            _suppressEvents = true;
            _undoNum.Value = _undoSlider.Value / 100.0;
            _suppressEvents = false;
            _parameters = ReadParametersFromControls();
            ParametersChanged?.Invoke(_parameters, true);
            _sliderSettleGuard.NotifyDragTick();
        };
        _undoSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();

        _undoNum.ValueChanged += (_, _) => OnStepperValueChanged(_undoNum, _undoSlider,
            SmoothParameters.MinUndo, SmoothParameters.MaxUndo);

        _edgeInfluenceSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents)
                return;
            _suppressEvents = true;
            _edgeInfluenceNum.Value = _edgeInfluenceSlider.Value / 100.0;
            _suppressEvents = false;
            _parameters = ReadParametersFromControls();
            ParametersChanged?.Invoke(_parameters, true);
            _sliderSettleGuard.NotifyDragTick();
        };
        _edgeInfluenceSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();

        _edgeInfluenceNum.ValueChanged += (_, _) => OnStepperValueChanged(_edgeInfluenceNum, _edgeInfluenceSlider,
            SmoothParameters.MinEdgeInfluence, SmoothParameters.MaxEdgeInfluence);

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

        _undoBtn.Click += (_, _) =>
        {
            if (!_preSelectionMode)
            {
                FlushPendingEdits();
                UndoRequested?.Invoke();
            }
        };
        _redoBtn.Click += (_, _) =>
        {
            if (!_preSelectionMode)
            {
                FlushPendingEdits();
                RedoRequested?.Invoke();
            }
        };
        _smoothBtn.Click += (_, _) =>
        {
            if (!_preSelectionMode)
            {
                FlushPendingEdits();
                SmoothStepRequested?.Invoke();
            }
        };
        _resetBtn.Click += (_, _) =>
        {
            _sliderSettleGuard.Stop();
            _stepperCommitTimer.Stop();
            _stepperTypingActive = false;
            _pendingStepperCommit = false;
            ResetRequested?.Invoke();
        };
        _cancelBtn.Click += (_, _) =>
        {
            _sliderSettleGuard.Stop();
            _stepperCommitTimer.Stop();
            _stepperTypingActive = false;
            _pendingStepperCommit = false;
            CancelRequested?.Invoke();
        };
        _goBtn.Click += (_, _) =>
        {
            if (!_preSelectionMode)
            {
                FlushPendingEdits();
                GoRequested?.Invoke();
            }
        };

        AttachStandardShortcuts(
            onUndo: () => { if (!_preSelectionMode) UndoRequested?.Invoke(); },
            onRedo: () => { if (!_preSelectionMode) RedoRequested?.Invoke(); },
            onCancel: () => CancelRequested?.Invoke(),
            onConfirm: () => { if (!_preSelectionMode) GoRequested?.Invoke(); },
            beforeInvoke: () =>
            {
                _sliderSettleGuard.Stop();
                FlushPendingStepperCommit();
            });
    }

    private void OnStepperValueChanged(NumericStepper stepper, Slider slider, double min, double max)
    {
        if (_suppressEvents)
            return;

        double clamped = Math.Clamp(stepper.Value, min, max);
        int sliderVal = (int)Math.Round(clamped * 100.0);

        _suppressEvents = true;
        slider.Value = Math.Clamp(sliderVal, slider.MinValue, slider.MaxValue);
        _suppressEvents = false;

        if (_stepperTypingActive)
        {
            _pendingStepperCommit = true;
            _stepperCommitTimer.Stop();
            _stepperCommitTimer.Start();
            return;
        }

        CommitParametersFromControls();
    }

    private void FlushPendingStepperCommit()
    {
        _stepperCommitTimer.Stop();
        _stepperTypingActive = false;
        if (_pendingStepperCommit)
        {
            _pendingStepperCommit = false;
            CommitParametersFromControls();
        }
    }

    private void OnControlChanged()
    {
        if (_suppressEvents)
            return;

        CommitParametersFromControls();
    }

    private void CommitParametersFromControls()
    {
        _sliderSettleGuard.Stop();
        _parameters = ReadParametersFromControls();
        UpdateBoundaryEnabledState(_parameters);
        ParametersChanged?.Invoke(_parameters, false);
    }

    private void CompleteSliderDrag()
    {
        if (_suppressEvents)
            return;

        _parameters = ReadParametersFromControls();
        DragCompleted?.Invoke();
    }

    private SmoothParameters ReadParametersFromControls()
    {
        return new SmoothParameters
        {
            SmoothU = _smoothUCheck.Checked ?? true,
            SmoothV = _smoothVCheck.Checked ?? true,
            TargetScope = (SmoothTargetScope)Math.Clamp(_targetScopeDropDown.SelectedIndex, 0, 1),
            SmoothingFactor = Math.Clamp(_factorNum.Value, SmoothParameters.MinSmoothingFactor, SmoothParameters.MaxSmoothingFactor),
            Undo = Math.Clamp(_undoNum.Value, SmoothParameters.MinUndo, SmoothParameters.MaxUndo),
            FixedEdges = _fixedEdgesCheck.Checked ?? true,
            BoundaryProtection = (SmoothBoundaryProtection)Math.Clamp(_boundaryProtectionDropDown.SelectedIndex, 0, 2),
            EdgeInfluence = Math.Clamp(_edgeInfluenceNum.Value, SmoothParameters.MinEdgeInfluence, SmoothParameters.MaxEdgeInfluence),
            ProxyDisplay = _proxyDisplayCheck.Checked ?? true,
            CheckDeviation = _checkDeviationCheck.Checked ?? false,
            KeepOriginals = _keepOriginalsCheck.Checked ?? false
        };
    }

    private void ApplyParametersToControls(SmoothParameters p)
    {
        _suppressEvents = true;
        try
        {
            _smoothUCheck.Checked = p.SmoothU;
            _smoothVCheck.Checked = p.SmoothV;
            _targetScopeDropDown.SelectedIndex = Math.Clamp((int)p.TargetScope, 0, 1);

            double factor = p.EffectiveSmoothingFactor;
            _factorNum.Value = factor;
            _factorSlider.Value = Math.Clamp((int)Math.Round(factor * 100.0), _factorSlider.MinValue, _factorSlider.MaxValue);

            double undo = p.EffectiveUndo;
            _undoNum.Value = undo;
            _undoSlider.Value = Math.Clamp((int)Math.Round(undo * 100.0), _undoSlider.MinValue, _undoSlider.MaxValue);

            _fixedEdgesCheck.Checked = p.FixedEdges;
            _boundaryProtectionDropDown.SelectedIndex = Math.Clamp((int)p.BoundaryProtection, 0, 2);

            double edgeInf = p.EffectiveEdgeInfluence;
            _edgeInfluenceNum.Value = edgeInf;
            _edgeInfluenceSlider.Value = Math.Clamp((int)Math.Round(edgeInf * 100.0), _edgeInfluenceSlider.MinValue, _edgeInfluenceSlider.MaxValue);

            _proxyDisplayCheck.Checked = p.ProxyDisplay;
            _checkDeviationCheck.Checked = p.CheckDeviation;
            _keepOriginalsCheck.Checked = p.KeepOriginals;

            UpdateBoundaryEnabledState(p);
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    private void UpdateBoundaryEnabledState(SmoothParameters p)
    {
        _boundaryProtectionDropDown.Enabled = p.FixedEdges;
        _edgeInfluenceSlider.Enabled = p.FixedEdges;
        _edgeInfluenceNum.Enabled = p.FixedEdges;
    }

    public void SyncState(
        SmoothParameters parameters,
        int curveCount,
        int surfaceCount,
        int selectedHullRowCount,
        int stepCount,
        SmoothSolveOutput? output,
        bool canUndo,
        bool canRedo)
    {
        _parameters = parameters;
        ApplyParametersToControls(parameters);

        _undoBtn.Enabled = !_preSelectionMode && canUndo;
        _redoBtn.Enabled = !_preSelectionMode && canRedo;
        _smoothBtn.Enabled = !_preSelectionMode && stepCount < SmoothParameters.MaxSteps;
        _goBtn.Enabled = !_preSelectionMode;

        UpdateDiagnosticsOnly(parameters, curveCount, surfaceCount, selectedHullRowCount, stepCount, output);
    }

    /// <summary>
    /// Updates only the footer status and diagnostics labels during interactive slider drags
    /// without writing back to slider or stepper controls.
    /// </summary>
    public void UpdateDiagnosticsOnly(
        SmoothParameters parameters,
        int curveCount,
        int surfaceCount,
        int selectedHullRowCount,
        int stepCount,
        SmoothSolveOutput? output)
    {
        if (_preSelectionMode)
            return;

        string targetSummary = (curveCount, surfaceCount) switch
        {
            ( > 0, > 0) => $"{curveCount} crv, {surfaceCount} srf",
            ( > 0, 0) => $"{curveCount} crv",
            _ => $"{surfaceCount} srf"
        };

        if (parameters.TargetScope == SmoothTargetScope.HullRows && selectedHullRowCount == 0 && surfaceCount > 0)
        {
            _statusLabel.TextColor = SystemColors.ControlText;
            _statusLabel.Text = $"{targetSummary} | Steps: {stepCount} | Click a CV hull row";
            _diagnosticsLabel.Text = "Shift+Click toggles multiple hull rows.";
            _warningLabel.Visible = false;
            return;
        }

        if (output is null || !output.Success || output.CoreResult is null)
        {
            _statusLabel.TextColor = Color.FromArgb(220, 80, 70);
            _statusLabel.Text = output?.ErrorMessage ?? "Ready";
            _diagnosticsLabel.Text = string.Empty;
            _warningLabel.Visible = false;
            return;
        }

        var core = output.CoreResult;
        _statusLabel.TextColor = SystemColors.ControlText;
        string rowSuffix = parameters.TargetScope == SmoothTargetScope.HullRows
            ? $" | {selectedHullRowCount} row(s)"
            : string.Empty;
        _statusLabel.Text = $"{targetSummary} | Steps: {stepCount}{rowSuffix}";

        string devText = parameters.CheckDeviation
            ? $" | Max Dev: {core.MaxGeometryDeviation:F4}"
            : string.Empty;
        _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
        _diagnosticsLabel.Text = $"Max CV Move: {core.MaxCvDisplacement:F4}{devText}";

        if (!string.IsNullOrEmpty(output.FirstTrimWarning))
        {
            _warningLabel.Text = output.FirstTrimWarning;
            _warningLabel.Visible = true;
        }
        else if (stepCount >= SmoothParameters.MaxSteps)
        {
            _warningLabel.Text = $"Reached maximum step limit ({SmoothParameters.MaxSteps}).";
            _warningLabel.Visible = true;
        }
        else
        {
            _warningLabel.Visible = false;
        }
    }

    protected override void OnClosed(EventArgs e)
    {
        _sliderSettleGuard.Stop();
        _sliderSettleGuard.Dispose();
        _stepperCommitTimer.Stop();
        _stepperCommitTimer.Dispose();
        base.OnClosed(e);
    }
}
