using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.TrimConvert;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact modeless Alias 2026-style Control Window for Surface Edit > Trim Convert.
/// Built on <see cref="AliasControlFormBase"/> and <see cref="ControlWindowPrimitives"/>.
/// </summary>
public sealed class FreeformTrimConvertDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 320;
    private const int BaseClientHeight = 396;
    private const int SmallLabelWidth = 58;

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private TrimConvertParameters _parameters;
    private readonly UITimer _stepperCommitTimer;
    private bool _stepperTypingActive;
    private bool _pendingStepperCommit;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _goBtn.Enabled = !active;
        _autoFitBtn.Enabled = !active;
        _switchUvBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;

        if (active)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select 4-sided trimmed surface to convert";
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
    /// Synchronizes any typed stepper values immediately before launching or committing the session
    /// so edits made right before picking or pressing Go are never lost.
    /// </summary>
    public void FlushPendingEdits()
    {
        if (_suppressEvents)
            return;

        FlushPendingStepperCommit();
    }

    // --- Topology Controls ---
    private readonly NumericStepper _uDegNum = ControlWindowPrimitives.CreateStepper(
        TrimConvertParameters.MinDegree, TrimConvertParameters.MaxDegree, 1, 0, 56,
        "Output surface U degree (1..9)");
    private readonly NumericStepper _uSpansNum = ControlWindowPrimitives.CreateStepper(
        TrimConvertParameters.MinSpans, TrimConvertParameters.MaxSpans, 1, 0, 56,
        "Output surface U span count (1..20)");
    private readonly NumericStepper _vDegNum = ControlWindowPrimitives.CreateStepper(
        TrimConvertParameters.MinDegree, TrimConvertParameters.MaxDegree, 1, 0, 56,
        "Output surface V degree (1..9)");
    private readonly NumericStepper _vSpansNum = ControlWindowPrimitives.CreateStepper(
        TrimConvertParameters.MinSpans, TrimConvertParameters.MaxSpans, 1, 0, 56,
        "Output surface V span count (1..20)");

    private readonly Button _autoFitBtn = ControlWindowPrimitives.CreateButton(
        "Auto Fit", -1, "Automatically find minimal Class-A degree and spans within document tolerance");
    private readonly Button _switchUvBtn = ControlWindowPrimitives.CreateButton(
        "Switch U/V", -1, "Swap U and V parameterization directions");

    private readonly DropDown _hullModeDropDown = ControlWindowPrimitives.CreateCompactDropDown(
        "Off", "Smooth", "Planar");

    private readonly CheckBox _keepOriginalsCheck = ControlWindowPrimitives.CreateCheckBox(
        "Keep Originals",
        "Keep original trimmed surface(s) and create new untrimmed surface(s)");

    // --- Control Options ---
    private readonly CheckBox _controlPolygonCheck = ControlWindowPrimitives.CreateCheckBox(
        "Control Polygon",
        "Display active orange CV control polygon and control points");
    private readonly CheckBox _uvDirectionCheck = ControlWindowPrimitives.CreateCheckBox(
        "UV Direction",
        "Display red U and green V direction arrows at surface center");
    private readonly CheckBox _surfaceDevCheck = ControlWindowPrimitives.CreateCheckBox(
        "Surface Dev",
        "Display maximum 3D surface deviation marker and HUD badge");
    private readonly CheckBox _edgeDevCheck = ControlWindowPrimitives.CreateCheckBox(
        "Edge Deviations",
        "Display maximum 3D deviation markers for all 4 boundary edges");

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
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Reset", 52, "Reset options to defaults");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel without modifying surfaces (Esc)");
    private readonly Button _goBtn = ControlWindowPrimitives.CreateButton("Go", 54, "Apply Trim Convert (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<TrimConvertParameters>? ParametersChanged;
    public event Action? AutoFitRequested;
    public event Action? SwitchUvRequested;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? CancelRequested;
    public event Action? GoRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformTrimConvertDialog(TrimConvertParameters initialParameters)
    {
        Title = "Trim Convert";
        _parameters = initialParameters ?? TrimConvertParameters.Default;
        _stepperCommitTimer = new UITimer { Interval = 0.50 };
        _stepperCommitTimer.Elapsed += (_, _) => FlushPendingStepperCommit();

        _hullModeDropDown.ToolTip = "Off: raw fit | Smooth: balanced uniform CVs & gentle hull fairing | Planar: strong planar hulls with uniform CVs";
        _allDropDowns = [_hullModeDropDown];
        _allSteppers = [_uDegNum, _uSpansNum, _vDegNum, _vSpansNum];
        _allSpaceControls = [_keepOriginalsCheck, _controlPolygonCheck, _uvDirectionCheck, _surfaceDevCheck, _edgeDevCheck];
        _allButtons = [_autoFitBtn, _switchUvBtn, _undoBtn, _redoBtn, _resetBtn, _cancelBtn, _goBtn];

        Content = BuildLayout();
        WireEvents();
        ApplyParametersToControls(_parameters);
        ApplyAdaptiveSizeAndLocation("TrimConvertDialog", BaseClientWidth, BaseClientHeight);
    }

    private Control BuildLayout()
    {
        var layout = new DynamicLayout { Spacing = new Size(4, 5), Padding = new Padding(4, 3, 4, 4) };

        layout.Add(ControlWindowPrimitives.MakeSectionHeader("Trim Convert"));

        layout.Add(new TableLayout
        {
            Spacing = new Size(6, 4),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("U Degree", SmallLabelWidth), false),
                    new TableCell(_uDegNum, true),
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("U Spans", SmallLabelWidth), false),
                    new TableCell(_uSpansNum, true)),
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("V Degree", SmallLabelWidth), false),
                    new TableCell(_vDegNum, true),
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("V Spans", SmallLabelWidth), false),
                    new TableCell(_vSpansNum, true))
            }
        });

        layout.Add(new TableLayout
        {
            Spacing = new Size(6, 0),
            Padding = new Padding(0, 2, 0, 2),
            Rows =
            {
                new TableRow(
                    new TableCell(_autoFitBtn, true),
                    new TableCell(_switchUvBtn, true))
            }
        });

        layout.Add(ControlWindowPrimitives.MakeLabeledRow("Hull Layout", _hullModeDropDown, 72));
        layout.Add(_keepOriginalsCheck);

        layout.Add(ControlWindowPrimitives.CreateDivider());
        layout.Add(ControlWindowPrimitives.MakeSectionHeader("Control Options"));
        layout.Add(new TableLayout
        {
            Spacing = new Size(8, 2),
            Rows =
            {
                new TableRow(
                    new TableCell(_controlPolygonCheck, true),
                    new TableCell(_uvDirectionCheck, true)),
                new TableRow(
                    new TableCell(_surfaceDevCheck, true),
                    new TableCell(_edgeDevCheck, true))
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
            Spacing = new Size(4, 0),
            Padding = new Padding(0, 2, 0, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_undoBtn, false),
                    new TableCell(_redoBtn, false),
                    new TableCell(_resetBtn, false),
                    new TableCell(new Panel(), true),
                    new TableCell(_cancelBtn, false),
                    new TableCell(_goBtn, false))
            }
        });

        return layout;
    }

    private void WireEvents()
    {
        _uDegNum.ValueChanged += (_, _) => OnStepperValueChanged();
        _uSpansNum.ValueChanged += (_, _) => OnStepperValueChanged();
        _vDegNum.ValueChanged += (_, _) => OnStepperValueChanged();
        _vSpansNum.ValueChanged += (_, _) => OnStepperValueChanged();
        _hullModeDropDown.SelectedIndexChanged += (_, _) => OnControlChanged();
        _keepOriginalsCheck.CheckedChanged += (_, _) => OnControlChanged();
        _controlPolygonCheck.CheckedChanged += (_, _) => OnControlChanged();
        _uvDirectionCheck.CheckedChanged += (_, _) => OnControlChanged();
        _surfaceDevCheck.CheckedChanged += (_, _) => OnControlChanged();
        _edgeDevCheck.CheckedChanged += (_, _) => OnControlChanged();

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

        _autoFitBtn.Click += (_, _) => { if (!_preSelectionMode) { FlushPendingStepperCommit(); AutoFitRequested?.Invoke(); } };
        _switchUvBtn.Click += (_, _) => { if (!_preSelectionMode) { FlushPendingStepperCommit(); SwitchUvRequested?.Invoke(); } };
        _undoBtn.Click += (_, _) => { if (!_preSelectionMode) { FlushPendingStepperCommit(); UndoRequested?.Invoke(); } };
        _redoBtn.Click += (_, _) => { if (!_preSelectionMode) { FlushPendingStepperCommit(); RedoRequested?.Invoke(); } };
        _resetBtn.Click += (_, _) => { _stepperCommitTimer.Stop(); _stepperTypingActive = false; _pendingStepperCommit = false; ResetRequested?.Invoke(); };
        _cancelBtn.Click += (_, _) => { _stepperCommitTimer.Stop(); _stepperTypingActive = false; _pendingStepperCommit = false; CancelRequested?.Invoke(); };
        _goBtn.Click += (_, _) => { if (!_preSelectionMode) { FlushPendingStepperCommit(); GoRequested?.Invoke(); } };

        AttachStandardShortcuts(
            onUndo: () => { if (!_preSelectionMode) UndoRequested?.Invoke(); },
            onRedo: () => { if (!_preSelectionMode) RedoRequested?.Invoke(); },
            onCancel: () => CancelRequested?.Invoke(),
            onConfirm: () => { if (!_preSelectionMode) GoRequested?.Invoke(); },
            beforeInvoke: FlushPendingStepperCommit);
    }

    private void OnStepperValueChanged()
    {
        if (_suppressEvents)
            return;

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
        _parameters = _parameters with
        {
            UDegree = (int)Math.Round(_uDegNum.Value),
            USpans = (int)Math.Round(_uSpansNum.Value),
            VDegree = (int)Math.Round(_vDegNum.Value),
            VSpans = (int)Math.Round(_vSpansNum.Value),
            HullMode = (TrimConvertHullMode)Math.Clamp(_hullModeDropDown.SelectedIndex, 0, 2),
            KeepOriginals = _keepOriginalsCheck.Checked == true,
            ShowControlPolygon = _controlPolygonCheck.Checked == true,
            ShowUVDirection = _uvDirectionCheck.Checked == true,
            ShowSurfaceDeviation = _surfaceDevCheck.Checked == true,
            ShowEdgeDeviations = _edgeDevCheck.Checked == true
        };

        ParametersChanged?.Invoke(_parameters);
    }

    private void ApplyParametersToControls(TrimConvertParameters p)
    {
        _suppressEvents = true;
        try
        {
            _uDegNum.Value = p.EffectiveUDegree;
            _uSpansNum.Value = p.EffectiveUSpans;
            _vDegNum.Value = p.EffectiveVDegree;
            _vSpansNum.Value = p.EffectiveVSpans;
            _hullModeDropDown.SelectedIndex = Math.Clamp((int)p.HullMode, 0, 2);
            _keepOriginalsCheck.Checked = p.KeepOriginals;
            _controlPolygonCheck.Checked = p.ShowControlPolygon;
            _uvDirectionCheck.Checked = p.ShowUVDirection;
            _surfaceDevCheck.Checked = p.ShowSurfaceDeviation;
            _edgeDevCheck.Checked = p.ShowEdgeDeviations;
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    public void SyncState(
        TrimConvertParameters parameters,
        int targetCount,
        TrimConvertSolveOutput? output,
        double docTolerance,
        bool canUndo,
        bool canRedo)
    {
        _parameters = parameters;
        ApplyParametersToControls(parameters);

        _undoBtn.Enabled = !_preSelectionMode && canUndo;
        _redoBtn.Enabled = !_preSelectionMode && canRedo;

        if (_preSelectionMode)
            return;

        bool allSubFaces = output?.AllPolysurfaceSubFaces == true;
        _keepOriginalsCheck.Enabled = !allSubFaces;
        _keepOriginalsCheck.ToolTip = allSubFaces
            ? "Polysurface sub-faces always output as new independent surfaces."
            : "Keep original trimmed surface(s) and create new untrimmed surface(s)";

        _goBtn.Enabled = output is { Success: true } && output.Targets.Count > 0;

        if (output is null || !output.Success)
        {
            _statusLabel.TextColor = Color.FromArgb(220, 80, 70);
            _statusLabel.Text = $"{targetCount} surface(s) | Solve failed";
            _diagnosticsLabel.Text = output?.ErrorMessage ?? "Unable to convert trimmed surface.";
            _warningLabel.Visible = false;
            return;
        }

        double tol = Math.Max(docTolerance, 1e-5);
        bool devPass = output.OverallMaxSurfaceDeviation <= tol && output.OverallMaxEdgeDeviation <= tol;
        _statusLabel.TextColor = SystemColors.ControlText;
        _statusLabel.Text = $"{targetCount} surface(s) | U: {parameters.EffectiveUDegree}°×{parameters.EffectiveUSpans}sp  V: {parameters.EffectiveVDegree}°×{parameters.EffectiveVSpans}sp (NR)";
        _diagnosticsLabel.TextColor = devPass ? ControlWindowPrimitives.MutedTextColor : Color.FromArgb(220, 140, 30);
        _diagnosticsLabel.Text = $"Srf Max: {output.OverallMaxSurfaceDeviation:F4}  |  Edge Max: {output.OverallMaxEdgeDeviation:F4}";

        if (output.AnyPolysurfaceSubFace)
        {
            _warningLabel.Visible = true;
            _warningLabel.Text = "Polysurface sub-face(s) will be created as new untrimmed surfaces.";
        }
        else if (output.OverallMaxSurfaceDeviation > Math.Max(tol * 50.0, 0.05) ||
                 output.OverallMaxEdgeDeviation > Math.Max(tol * 50.0, 0.05))
        {
            _warningLabel.Visible = true;
            _warningLabel.Text = "Large deviation detected. Try Auto Fit or raise degree.";
        }
        else
        {
            _warningLabel.Visible = false;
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

    protected override void OnClosed(EventArgs e)
    {
        _stepperCommitTimer.Stop();
        _stepperCommitTimer.Dispose();
        base.OnClosed(e);
    }
}
