using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.PlanarizeCurve;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact modeless Alias 2026-style Control Window for Curve Edit > Curve Planarize.
/// Built on <see cref="AliasControlFormBase"/> and <see cref="ControlWindowPrimitives"/>.
/// </summary>
public sealed class FreeformCurvePlanarizeDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 312;
    private const int BaseClientHeight = 268;
    private const int LabelWidth = 88;

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private CurvePlanarizeParameters _parameters;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _goBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;

        if (active)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select curve(s) or surface edge(s), Enter to continue";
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

    // --- Tool Options Controls ---
    private readonly DropDown _planeDropDown = ControlWindowPrimitives.CreateCompactDropDown(
        "Best", "View", "CPlane");

    private readonly CheckBox _lockEndsCheck = ControlWindowPrimitives.CreateCheckBox(
        "Lock Ends",
        "Keep curve endpoints fixed while planarizing in Best mode");

    private readonly CheckBox _keepOriginalsCheck = ControlWindowPrimitives.CreateCheckBox(
        "Keep Originals",
        "Keep the original curve(s) and create new planarized curve(s)");

    // --- Control Options ---
    private readonly CheckBox _proxyDisplayCheck = ControlWindowPrimitives.CreateCheckBox(
        "Proxy Display",
        "Show green proxy of original unmodified curve and CV hull");

    private readonly CheckBox _checkDeviationCheck = ControlWindowPrimitives.CreateCheckBox(
        "Check Deviation",
        "Measure and display maximum 3D deviation between original and planarized curves");

    private readonly CheckBox _showPlaneCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Plane",
        "Display target projection plane wireframe reference in the viewport");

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
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel without modifying curves (Esc)");
    private readonly Button _goBtn = ControlWindowPrimitives.CreateButton("Go", 54, "Apply Curve Planarize (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<CurvePlanarizeParameters>? ParametersChanged;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? CancelRequested;
    public event Action? GoRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => Array.Empty<NumericStepper>();
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformCurvePlanarizeDialog(CurvePlanarizeParameters initialParameters)
    {
        Title = "Curve Planarize";
        _parameters = initialParameters ?? CurvePlanarizeParameters.Default;

        _allDropDowns = [_planeDropDown];
        _allSpaceControls = [_lockEndsCheck, _keepOriginalsCheck, _proxyDisplayCheck, _checkDeviationCheck, _showPlaneCheck];
        _allButtons = [_undoBtn, _redoBtn, _resetBtn, _cancelBtn, _goBtn];

        Content = BuildLayout();
        WireEvents();
        ApplyParametersToControls(_parameters);
        ApplyAdaptiveSizeAndLocation("CurvePlanarizeDialog", BaseClientWidth, BaseClientHeight);
    }

    private Control BuildLayout()
    {
        var layout = new DynamicLayout { Spacing = new Size(4, 5), Padding = new Padding(4, 3, 4, 4) };

        layout.Add(ControlWindowPrimitives.MakeSectionHeader("Curve Planarize"));
        layout.Add(BuildLabeledRow("Plane", _planeDropDown));
        layout.Add(BuildIndentedRow(_lockEndsCheck));
        layout.Add(BuildIndentedRow(_keepOriginalsCheck));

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
                    new TableCell(_showPlaneCheck, true),
                    new TableCell(new Panel(), true))
            }
        });

        layout.Add(ControlWindowPrimitives.CreateDivider());
        layout.Add(_statusLabel);
        layout.Add(_diagnosticsLabel);
        layout.Add(_warningLabel);
        layout.Add(null);

        layout.Add(ControlWindowPrimitives.CreateDivider());
        layout.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_undoBtn, false),
                    new TableCell(_redoBtn, false),
                    new TableCell(new Panel(), true),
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

    private static Control BuildIndentedRow(Control control) => new TableLayout
    {
        Spacing = new Size(4, 0),
        Rows =
        {
            new TableRow(
                new TableCell(new Panel { Width = LabelWidth }, false),
                new TableCell(control, true))
        }
    };

    private void WireEvents()
    {
        _planeDropDown.SelectedIndexChanged += (_, _) => OnUiValueChanged();
        _lockEndsCheck.CheckedChanged += (_, _) => OnUiValueChanged();
        _keepOriginalsCheck.CheckedChanged += (_, _) => OnUiValueChanged();
        _proxyDisplayCheck.CheckedChanged += (_, _) => OnUiValueChanged();
        _checkDeviationCheck.CheckedChanged += (_, _) => OnUiValueChanged();
        _showPlaneCheck.CheckedChanged += (_, _) => OnUiValueChanged();

        _undoBtn.Click += (_, _) => UndoRequested?.Invoke();
        _redoBtn.Click += (_, _) => RedoRequested?.Invoke();
        _resetBtn.Click += (_, _) => ResetRequested?.Invoke();
        _cancelBtn.Click += (_, _) => CancelRequested?.Invoke();
        _goBtn.Click += (_, _) => GoRequested?.Invoke();

        AttachStandardShortcuts(
            onUndo: () => UndoRequested?.Invoke(),
            onRedo: () => RedoRequested?.Invoke(),
            onCancel: () => CancelRequested?.Invoke(),
            onConfirm: () => { if (!_preSelectionMode) GoRequested?.Invoke(); });
    }

    private void OnUiValueChanged()
    {
        if (_suppressEvents)
            return;

        _parameters = ReadParametersFromControls();
        UpdateDynamicAvailability(_parameters);
        ParametersChanged?.Invoke(_parameters);
    }

    private CurvePlanarizeParameters ReadParametersFromControls()
    {
        return new CurvePlanarizeParameters
        {
            PlaneMode = (CurvePlanarizePlaneMode)System.Math.Clamp(_planeDropDown.SelectedIndex, 0, 2),
            LockEnds = _lockEndsCheck.Checked ?? false,
            KeepOriginals = _keepOriginalsCheck.Checked ?? false,
            ProxyDisplay = _proxyDisplayCheck.Checked ?? true,
            CheckDeviation = _checkDeviationCheck.Checked ?? false,
            ShowPlane = _showPlaneCheck.Checked ?? false
        };
    }

    public void SyncState(
        CurvePlanarizeParameters parameters,
        int targetCount,
        CurvePlanarizeSolveOutput? output,
        bool canUndo,
        bool canRedo)
    {
        _parameters = parameters;
        ApplyParametersToControls(parameters);

        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;

        UpdateDiagnostics(parameters, targetCount, output);
    }

    private void ApplyParametersToControls(CurvePlanarizeParameters p)
    {
        _suppressEvents = true;
        try
        {
            _planeDropDown.SelectedIndex = (int)p.PlaneMode;
            _lockEndsCheck.Checked = p.LockEnds;
            _keepOriginalsCheck.Checked = p.KeepOriginals;
            _proxyDisplayCheck.Checked = p.ProxyDisplay;
            _checkDeviationCheck.Checked = p.CheckDeviation;
            _showPlaneCheck.Checked = p.ShowPlane;
            UpdateDynamicAvailability(p);
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    private void UpdateDynamicAvailability(CurvePlanarizeParameters p)
    {
        _lockEndsCheck.Enabled = p.PlaneMode == CurvePlanarizePlaneMode.Best;
    }

    private void UpdateDiagnostics(
        CurvePlanarizeParameters p,
        int targetCount,
        CurvePlanarizeSolveOutput? output)
    {
        if (output is null || !output.Success || output.CoreResult is null)
        {
            _statusLabel.Text = output?.ErrorMessage ?? "Ready";
            _diagnosticsLabel.Text = string.Empty;
            _warningLabel.Visible = false;
            return;
        }

        var core = output.CoreResult;
        string modeLabel = p.PlaneMode switch
        {
            CurvePlanarizePlaneMode.Best => p.LockEnds ? "Best (Lock Ends)" : "Best",
            CurvePlanarizePlaneMode.View => "View",
            CurvePlanarizePlaneMode.CPlane => "CPlane",
            _ => p.PlaneMode.ToString()
        };

        string actionLabel = p.KeepOriginals ? "Keep Originals" : "In-Place";
        _statusLabel.Text = $"{modeLabel}: {targetCount} curve(s) ({actionLabel})";

        string devText = p.CheckDeviation
            ? $" | Max Crv Dev: {core.MaxCurveDeviation:F4}"
            : string.Empty;
        _diagnosticsLabel.Text =
            $"Max CV Move: {core.MaxCvDisplacement:F4}{devText} | Planarity: {core.MaxPlanarityResidual:E2}";

        var warnings = new List<string>();
        if (output.SurfaceEdgeCount > 0)
            warnings.Add($"{output.SurfaceEdgeCount} surface edge(s) will output as new curve(s).");
        if (core.ViewFallbackCount > 0)
            warnings.Add($"View collinear on {core.ViewFallbackCount} curve(s) → Best fit.");

        if (warnings.Count > 0)
        {
            _warningLabel.Text = string.Join(" ", warnings);
            _warningLabel.Visible = true;
        }
        else
        {
            _warningLabel.Visible = false;
        }
    }
}
