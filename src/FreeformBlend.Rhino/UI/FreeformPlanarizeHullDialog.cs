using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.PlanarizeHull;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact modeless Alias 2026-style Control Window for Surface Edit > Planarize Hull.
/// Built on <see cref="AliasControlFormBase"/> and <see cref="ControlWindowPrimitives"/>.
/// </summary>
public sealed class FreeformPlanarizeHullDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 312;
    private const int BaseClientHeight = 330;
    private const int LabelWidth = 88;

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private PlanarizeHullParameters _parameters;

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
            _statusLabel.Text = prompt ?? "Select single-face surface(s), Enter to continue";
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
    private readonly DropDown _typeDropDown = ControlWindowPrimitives.CreateCompactDropDown(
        "Single", "All U", "All V", "U and V");

    private readonly DropDown _planeDropDown = ControlWindowPrimitives.CreateCompactDropDown(
        "View based", "Best fit");

    private readonly CheckBox _includeEdgesCheck = ControlWindowPrimitives.CreateCheckBox(
        "Include Edges",
        "Also planarize outermost first and last CV rows in All U / All V / U and V modes");

    private readonly Slider _iterationsSlider = ControlWindowPrimitives.CreateSmoothSlider(
        PlanarizeHullParameters.MinIterations,
        PlanarizeHullParameters.MaxIterations,
        10);

    private readonly NumericStepper _iterationsNum = ControlWindowPrimitives.CreateStepper(
        PlanarizeHullParameters.MinIterations,
        PlanarizeHullParameters.MaxIterations,
        1.0,
        0,
        54,
        "Number of alternating U/V passes in U and V mode (1..100)");

    private readonly Panel _iterationsRowPanel;

    private readonly DropDown _projectVectorDropDown = ControlWindowPrimitives.CreateCompactDropDown(
        "Adaptive", "Closest point", "Closest boundary");

    // --- Control Options ---
    private readonly CheckBox _proxyDisplayCheck = ControlWindowPrimitives.CreateCheckBox(
        "Proxy Display",
        "Show green proxy of original unmodified CV hull");

    private readonly CheckBox _checkDeviationCheck = ControlWindowPrimitives.CreateCheckBox(
        "Check Deviation",
        "Measure and display maximum surface deviation between original and planarized surfaces");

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
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Reset", 52, "Reset options and clear selected hull rows");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel without modifying original surfaces (Esc)");
    private readonly Button _goBtn = ControlWindowPrimitives.CreateButton("Go", 54, "Apply Planarize Hull In-Place (Enter / Space)");

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<PlanarizeHullParameters>? ParametersChanged;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? CancelRequested;
    public event Action? GoRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformPlanarizeHullDialog(PlanarizeHullParameters initialParameters)
    {
        Title = "Planarize Hull";
        _parameters = initialParameters ?? PlanarizeHullParameters.Default;

        _allDropDowns = [_typeDropDown, _planeDropDown, _projectVectorDropDown];
        _allSteppers = [_iterationsNum];
        _allSpaceControls = [_includeEdgesCheck, _proxyDisplayCheck, _checkDeviationCheck, _showPlaneCheck];
        _allButtons = [_undoBtn, _redoBtn, _resetBtn, _cancelBtn, _goBtn];

        _iterationsRowPanel = new Panel
        {
            Content = new TableLayout
            {
                Spacing = new Size(4, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(ControlWindowPrimitives.MakeLeftLabel("Iterations", LabelWidth), false),
                        new TableCell(_iterationsSlider, true),
                        new TableCell(_iterationsNum, false))
                }
            }
        };

        Content = BuildLayout();
        WireEvents();
        ApplyParametersToControls(_parameters);
        ApplyAdaptiveSizeAndLocation("PlanarizeHullDialog", BaseClientWidth, BaseClientHeight);
    }

    private Control BuildLayout()
    {
        var layout = new DynamicLayout { Spacing = new Size(4, 5), Padding = new Padding(4, 3, 4, 4) };

        layout.Add(ControlWindowPrimitives.MakeSectionHeader("Planarize Hull"));
        layout.Add(BuildLabeledRow("Type", _typeDropDown));
        layout.Add(BuildLabeledRow("Plane", _planeDropDown));
        layout.Add(BuildLabeledRow("Project Vector", _projectVectorDropDown));
        layout.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(new Panel { Width = LabelWidth }, false),
                    new TableCell(_includeEdgesCheck, true))
            }
        });
        layout.Add(_iterationsRowPanel);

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

    private void WireEvents()
    {
        _typeDropDown.SelectedIndexChanged += (_, _) => OnUiValueChanged();
        _planeDropDown.SelectedIndexChanged += (_, _) => OnUiValueChanged();
        _projectVectorDropDown.SelectedIndexChanged += (_, _) => OnUiValueChanged();
        _includeEdgesCheck.CheckedChanged += (_, _) => OnUiValueChanged();
        _proxyDisplayCheck.CheckedChanged += (_, _) => OnUiValueChanged();
        _checkDeviationCheck.CheckedChanged += (_, _) => OnUiValueChanged();
        _showPlaneCheck.CheckedChanged += (_, _) => OnUiValueChanged();

        _iterationsSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents)
                return;
            _suppressEvents = true;
            _iterationsNum.Value = _iterationsSlider.Value;
            _suppressEvents = false;
            OnUiValueChanged();
        };

        _iterationsNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents)
                return;
            int val = System.Math.Clamp((int)System.Math.Round(_iterationsNum.Value),
                PlanarizeHullParameters.MinIterations, PlanarizeHullParameters.MaxIterations);
            _suppressEvents = true;
            _iterationsSlider.Value = val;
            _suppressEvents = false;
            OnUiValueChanged();
        };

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
        UpdateDynamicVisibility(_parameters);
        ParametersChanged?.Invoke(_parameters);
    }

    private PlanarizeHullParameters ReadParametersFromControls()
    {
        int iter = System.Math.Clamp(
            (int)System.Math.Round(_iterationsNum.Value),
            PlanarizeHullParameters.MinIterations,
            PlanarizeHullParameters.MaxIterations);

        return new PlanarizeHullParameters
        {
            Type = (PlanarizeHullType)System.Math.Clamp(_typeDropDown.SelectedIndex, 0, 3),
            PlaneMode = (PlanarizePlaneMode)System.Math.Clamp(_planeDropDown.SelectedIndex, 0, 1),
            IncludeEdges = _includeEdgesCheck.Checked ?? false,
            Iterations = iter,
            ProjectVector = (PlanarizeProjectVector)System.Math.Clamp(_projectVectorDropDown.SelectedIndex, 0, 2),
            ProxyDisplay = _proxyDisplayCheck.Checked ?? true,
            CheckDeviation = _checkDeviationCheck.Checked ?? false,
            ShowPlane = _showPlaneCheck.Checked ?? false
        };
    }

    public void SyncState(
        PlanarizeHullParameters parameters,
        int targetSurfaceCount,
        int selectedRowCount,
        PlanarizeHullSolveOutput? output,
        bool canUndo,
        bool canRedo)
    {
        _parameters = parameters;
        ApplyParametersToControls(parameters);

        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;

        UpdateDiagnostics(parameters, targetSurfaceCount, selectedRowCount, output);
    }

    private void ApplyParametersToControls(PlanarizeHullParameters p)
    {
        _suppressEvents = true;
        try
        {
            _typeDropDown.SelectedIndex = (int)p.Type;
            _planeDropDown.SelectedIndex = (int)p.PlaneMode;
            _projectVectorDropDown.SelectedIndex = (int)p.ProjectVector;
            _includeEdgesCheck.Checked = p.IncludeEdges;
            _iterationsSlider.Value = p.EffectiveIterations;
            _iterationsNum.Value = p.EffectiveIterations;
            _proxyDisplayCheck.Checked = p.ProxyDisplay;
            _checkDeviationCheck.Checked = p.CheckDeviation;
            _showPlaneCheck.Checked = p.ShowPlane;
            UpdateDynamicVisibility(p);
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    private void UpdateDynamicVisibility(PlanarizeHullParameters p)
    {
        _includeEdgesCheck.Enabled = p.Type != PlanarizeHullType.Single;
        _iterationsRowPanel.Visible = p.Type == PlanarizeHullType.UAndV;
    }

    private void UpdateDiagnostics(
        PlanarizeHullParameters p,
        int surfaceCount,
        int selectedRowCount,
        PlanarizeHullSolveOutput? output)
    {
        if (p.Type == PlanarizeHullType.Single && selectedRowCount == 0)
        {
            _statusLabel.Text = $"Single: Click a CV hull line ({surfaceCount} srf). Shift+Click for multi-surface.";
            _diagnosticsLabel.Text = "No hull row selected yet.";
            _warningLabel.Visible = false;
            return;
        }

        if (output is null || !output.Success || output.CoreResult is null)
        {
            _statusLabel.Text = output?.ErrorMessage ?? "Ready";
            _diagnosticsLabel.Text = string.Empty;
            _warningLabel.Visible = false;
            return;
        }

        var core = output.CoreResult;
        _statusLabel.Text = p.Type switch
        {
            PlanarizeHullType.Single => selectedRowCount > 1
                ? $"Single: {selectedRowCount} hull rows across {surfaceCount} srf ({p.PlaneMode})"
                : $"Single: 1 hull row ({p.PlaneMode})",
            PlanarizeHullType.UAndV => $"U and V: {surfaceCount} srf ({core.IterationsPerformed} iter)",
            PlanarizeHullType.AllU => $"All U: {surfaceCount} srf ({core.RowResults.Count} rows)",
            PlanarizeHullType.AllV => $"All V: {surfaceCount} srf ({core.RowResults.Count} rows)",
            _ => $"{surfaceCount} srf"
        };

        string devText = p.CheckDeviation
            ? $" | Max Srf Dev: {core.MaxSurfaceDeviation:F4}"
            : string.Empty;
        _diagnosticsLabel.Text =
            $"Max CV Move: {core.MaxCvDisplacement:F4}{devText} | Planarity: {core.MaxPlanarityResidual:E2}";

        var warnings = new List<string>();
        if (!string.IsNullOrEmpty(output.FirstTrimWarning))
            warnings.Add(output.FirstTrimWarning);
        if (core.ViewFallbackCount > 0)
            warnings.Add($"View collinear on {core.ViewFallbackCount} row(s) → Best fit.");
        if (core.ProjectionFallbackCount > 0)
            warnings.Add($"Parallel cross-hull fallback on {core.ProjectionFallbackCount} CV(s) → Closest point.");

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
