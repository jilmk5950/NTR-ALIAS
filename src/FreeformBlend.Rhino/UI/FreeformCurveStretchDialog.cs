using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Stretch;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact modeless Autodesk Alias 2026-style Control Window for Curve Edit > Stretch.
/// Built on <see cref="AliasControlFormBase"/> and <see cref="ControlWindowPrimitives"/>.
/// </summary>
public sealed class FreeformCurveStretchDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 324;
    private const int BaseClientHeight = 456;
    private const int LabelWidth = 82;

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private int _maxHandles = 2;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _goBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;
        _removeHandleBtn.Enabled = !active;
        _addHandleBtn.Enabled = !active;
        _activeHandleDropDown.Enabled = !active;
        _paramStepper.Enabled = !active;
        _tangentToggleBtn.Enabled = !active;
        _resetTangentBtn.Enabled = !active;
        _tanScaleSlider.Enabled = !active;
        _tanScaleStepper.Enabled = !active;
        _orientXBtn.Enabled = !active;
        _orientYBtn.Enabled = !active;
        _orientZBtn.Enabled = !active;
        _flipTanBtn.Enabled = !active;

        if (active)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select an open curve to stretch";
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
            _warningLabel.Visible = false;
        }
        else
        {
            _statusLabel.TextColor = SystemColors.ControlText;
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _activeHandleDropDown.Enabled = true;
            _tangentToggleBtn.Enabled = true;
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

    public void UpdateMaxHandles(int maxHandles)
    {
        _maxHandles = System.Math.Max(2, maxHandles);
    }
    private CurveStretchState _state;
    private CurveStretchPreferences _prefs;

    // --- Stretch Options ---
    private readonly DropDown _parameterDropDown = ControlWindowPrimitives.CreateCompactDropDown("Locked", "Floating");
    private readonly Button _removeHandleBtn = ControlWindowPrimitives.CreateButton("- Handles", 72, "Decrease handle count and redistribute handles uniformly along curve (min 2)");
    private readonly Label _handleCountLabel = ControlWindowPrimitives.MakeCenteredMutedLabel("2 / 4", 54);
    private readonly Button _addHandleBtn = ControlWindowPrimitives.CreateButton("+ Handles", 72, "Increase handle count and redistribute handles uniformly along curve (max Degree + 1)");

    private readonly DropDown _activeHandleDropDown = ControlWindowPrimitives.CreateCompactDropDown();
    private readonly NumericStepper _paramStepper = ControlWindowPrimitives.CreateStepper(0.0, 1.0, 0.01, 3, 70, "Normalized curve parameter t of the active handle");

    // --- Tangent Controls ---
    private readonly Button _tangentToggleBtn = ControlWindowPrimitives.CreateButton("Tangent On", 96, "Toggle 3D Tangent Manipulator and tangent lock on the active handle");
    private readonly Button _resetTangentBtn = ControlWindowPrimitives.CreateButton("Reset Tan", 74, "Reset active handle tangent to its original curve derivative");

    private readonly Slider _tanScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(5, 500, 50);
    private readonly NumericStepper _tanScaleStepper = ControlWindowPrimitives.CreateStepper(0.05, 5.0, 0.05, 2, 62, "Active handle tangent scale factor");
    private readonly Button _orientXBtn = ControlWindowPrimitives.CreateButton("X", 36, "Orient active tangent along World X axis (click again to flip)");
    private readonly Button _orientYBtn = ControlWindowPrimitives.CreateButton("Y", 36, "Orient active tangent along World Y axis (click again to flip)");
    private readonly Button _orientZBtn = ControlWindowPrimitives.CreateButton("Z", 36, "Orient active tangent along World Z axis (click again to flip)");
    private readonly Button _flipTanBtn = ControlWindowPrimitives.CreateButton("Flip", 46, "Reverse active tangent direction");

    // --- Control Options ---
    private readonly CheckBox _keepOriginalsCheck = ControlWindowPrimitives.CreateCheckBox("Keep Originals", "Keep original curve and create a new stretched curve");
    private readonly CheckBox _proxyDisplayCheck = ControlWindowPrimitives.CreateCheckBox("Proxy Display", "Show unmodified original curve in green");
    private readonly CheckBox _showHullCheck = ControlWindowPrimitives.CreateCheckBox("Show CV Hull", "Display live control polygon and CVs");
    private readonly CheckBox _showCombCheck = ControlWindowPrimitives.CreateCheckBox("Curvature Comb", "Display real-time curvature comb on the stretched curve");

    private readonly Slider _combScaleSlider = ControlWindowPrimitives.CreateSmoothSlider(5, 500, 50);
    private readonly NumericStepper _combScaleStepper = ControlWindowPrimitives.CreateStepper(0.05, 20.0, 0.1, 2, 62, "Curvature comb visual scale");

    private readonly Slider _dragSensSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _dragSensStepper = ControlWindowPrimitives.CreateStepper(0, 100, 5, 0, 62, "Viewport drag sensitivity damping (0 = 1:1, 100 = ultra-fine)");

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
    private readonly Label _tipLabel = new()
    {
        Text = "Tip: Gumball = Axis/Plane | Center = Free/Snap | △ = Slide",
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        Wrap = WrapMode.Word
    };

    // --- Action Buttons ---
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo change (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Reset", 52, "Reset curve and handles to original state");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel without modifying curve (Esc)");
    private readonly Button _goBtn = ControlWindowPrimitives.CreateButton("Go", 54, "Apply Curve Stretch (Enter / Space)");

    private readonly SliderSettleGuard _tanScaleSettle;
    private readonly SliderSettleGuard _displaySliderSettle;

    private readonly DropDown[] _allDropDowns;
    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<CurveStretchParameterMode>? ParameterModeChanged;
    public event Action? AddHandleRequested;
    public event Action? RemoveHandleRequested;
    public event Action<int>? ActiveHandleSelected;
    public event Action<double>? ActiveHandleParamChanged;
    public event Action? ToggleActiveTangentRequested;
    public event Action? ResetActiveTangentRequested;
    public event Action<double, bool>? TangentScaleChanged;
    public event Action<Vec3>? OrientTangentAxisRequested;
    public event Action? FlipTangentRequested;
    public event Action<CurveStretchPreferences>? DisplayOptionsChanged;
    public event Action? SliderDragCompleted;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? CancelRequested;
    public event Action? GoRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => _allDropDowns;
    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformCurveStretchDialog(
        CurveStretchState initialState,
        CurveStretchPreferences initialPrefs,
        int maxHandles)
    {
        Title = "Curve Stretch";
        _state = initialState;
        _prefs = initialPrefs;
        _maxHandles = System.Math.Max(2, maxHandles);

        _tanScaleSettle = ControlWindowPrimitives.AttachSliderSettleTimer(() => SliderDragCompleted?.Invoke());
        _displaySliderSettle = ControlWindowPrimitives.AttachSliderSettleTimer(() => { });

        _allDropDowns = [_parameterDropDown, _activeHandleDropDown];
        _allSteppers = [_paramStepper, _tanScaleStepper, _combScaleStepper, _dragSensStepper];
        _allSpaceControls = [_keepOriginalsCheck, _proxyDisplayCheck, _showHullCheck, _showCombCheck];
        _allButtons =
        [
            _removeHandleBtn, _addHandleBtn, _tangentToggleBtn, _resetTangentBtn,
            _orientXBtn, _orientYBtn, _orientZBtn, _flipTanBtn,
            _undoBtn, _redoBtn, _resetBtn, _cancelBtn, _goBtn
        ];

        Content = BuildLayout();
        WireEvents();
        ApplyPreferencesToControls(_prefs);
        ApplyStateToControls(_state, output: null);
        ApplyAdaptiveSizeAndLocation("CurveStretchDialog", BaseClientWidth, BaseClientHeight);

        Closed += (_, _) =>
        {
            _tanScaleSettle.Dispose();
            _displaySliderSettle.Dispose();
        };
    }

    private Control BuildLayout()
    {
        var layout = new DynamicLayout { Spacing = new Size(4, 4), Padding = new Padding(4, 3, 4, 4) };

        // --- Stretch Options ---
        layout.Add(ControlWindowPrimitives.MakeSectionHeader("Stretch Curve Options"));
        layout.Add(ControlWindowPrimitives.MakeLabeledRow("Parameter", _parameterDropDown, LabelWidth));

        layout.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Handles", LabelWidth), false),
                    new TableCell(_removeHandleBtn, false),
                    new TableCell(_handleCountLabel, true),
                    new TableCell(_addHandleBtn, false))
            }
        });

        layout.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Active", LabelWidth), false),
                    new TableCell(_activeHandleDropDown, true),
                    new TableCell(_paramStepper, false))
            }
        });

        // --- Tangent Manipulator ---
        layout.Add(ControlWindowPrimitives.MakeSectionHeader("Tangent Manipulator"));
        layout.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Tangent", LabelWidth), false),
                    new TableCell(_tangentToggleBtn, true),
                    new TableCell(_resetTangentBtn, false))
            }
        });

        layout.Add(ControlWindowPrimitives.MakeSliderRow("Tan Scale", _tanScaleSlider, _tanScaleStepper, LabelWidth));
        layout.Add(new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Orient Axis", LabelWidth), false),
                    new TableCell(_orientXBtn, true),
                    new TableCell(_orientYBtn, true),
                    new TableCell(_orientZBtn, true),
                    new TableCell(_flipTanBtn, true))
            }
        });

        // --- Control Options ---
        layout.Add(ControlWindowPrimitives.MakeSectionHeader("Control Options"));
        layout.Add(ControlWindowPrimitives.MakeCheckPairRow(_keepOriginalsCheck, _proxyDisplayCheck));
        layout.Add(ControlWindowPrimitives.MakeCheckPairRow(_showHullCheck, _showCombCheck));
        layout.Add(ControlWindowPrimitives.MakeSliderRow("Comb Scale", _combScaleSlider, _combScaleStepper, LabelWidth));
        layout.Add(ControlWindowPrimitives.MakeSliderRow("Drag Sens.", _dragSensSlider, _dragSensStepper, LabelWidth));

        // --- Diagnostics ---
        layout.Add(ControlWindowPrimitives.CreateDivider());
        layout.Add(_statusLabel);
        layout.Add(_diagnosticsLabel);
        layout.Add(_warningLabel);
        layout.Add(_tipLabel);
        layout.Add(null);

        // --- Bottom Action Bar ---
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

    private void WireEvents()
    {
        _parameterDropDown.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            var mode = _parameterDropDown.SelectedIndex == 1
                ? CurveStretchParameterMode.Floating
                : CurveStretchParameterMode.Locked;
            ParameterModeChanged?.Invoke(mode);
        };

        _addHandleBtn.Click += (_, _) => AddHandleRequested?.Invoke();
        _removeHandleBtn.Click += (_, _) => RemoveHandleRequested?.Invoke();

        _activeHandleDropDown.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            int idx = _activeHandleDropDown.SelectedIndex;
            if (idx >= 0)
                ActiveHandleSelected?.Invoke(idx);
        };

        _paramStepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            ActiveHandleParamChanged?.Invoke(_paramStepper.Value);
        };

        _tangentToggleBtn.Click += (_, _) => ToggleActiveTangentRequested?.Invoke();
        _resetTangentBtn.Click += (_, _) => ResetActiveTangentRequested?.Invoke();

        _tanScaleSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            double scale = System.Math.Clamp(_tanScaleSlider.Value / 100.0, CurveStretchSolver.MinTangentScale, CurveStretchSolver.MaxTangentScale);
            _suppressEvents = true;
            _tanScaleStepper.Value = scale;
            _suppressEvents = false;
            _tanScaleSettle.NotifyDragTick();
            TangentScaleChanged?.Invoke(scale, true);
        };
        _tanScaleSlider.MouseUp += (_, _) => _tanScaleSettle.CompleteNow();

        _tanScaleStepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            double scale = System.Math.Clamp(_tanScaleStepper.Value, CurveStretchSolver.MinTangentScale, CurveStretchSolver.MaxTangentScale);
            _suppressEvents = true;
            _tanScaleSlider.Value = (int)System.Math.Round(scale * 100.0);
            _suppressEvents = false;
            TangentScaleChanged?.Invoke(scale, false);
        };

        _orientXBtn.Click += (_, _) => OrientTangentAxisRequested?.Invoke(Vec3.XAxis);
        _orientYBtn.Click += (_, _) => OrientTangentAxisRequested?.Invoke(Vec3.YAxis);
        _orientZBtn.Click += (_, _) => OrientTangentAxisRequested?.Invoke(Vec3.ZAxis);
        _flipTanBtn.Click += (_, _) => FlipTangentRequested?.Invoke();

        _keepOriginalsCheck.CheckedChanged += (_, _) => EmitDisplayOptions();
        _proxyDisplayCheck.CheckedChanged += (_, _) => EmitDisplayOptions();
        _showHullCheck.CheckedChanged += (_, _) => EmitDisplayOptions();
        _showCombCheck.CheckedChanged += (_, _) =>
        {
            UpdateDisplayAvailability();
            EmitDisplayOptions();
        };

        _combScaleSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            double v = System.Math.Clamp(_combScaleSlider.Value / 100.0, 0.05, 20.0);
            _suppressEvents = true;
            _combScaleStepper.Value = v;
            _suppressEvents = false;
            EmitDisplayOptions();
        };
        _combScaleStepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            double v = System.Math.Clamp(_combScaleStepper.Value, 0.05, 20.0);
            _suppressEvents = true;
            _combScaleSlider.Value = (int)System.Math.Clamp(System.Math.Round(v * 100.0), _combScaleSlider.MinValue, _combScaleSlider.MaxValue);
            _suppressEvents = false;
            EmitDisplayOptions();
        };

        _dragSensSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            int v = _dragSensSlider.Value;
            _suppressEvents = true;
            _dragSensStepper.Value = v;
            _suppressEvents = false;
            EmitDisplayOptions();
        };
        _dragSensStepper.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            int v = (int)System.Math.Clamp(System.Math.Round(_dragSensStepper.Value), 0, 100);
            _suppressEvents = true;
            _dragSensSlider.Value = v;
            _suppressEvents = false;
            EmitDisplayOptions();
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
            onConfirm: () => { if (!_preSelectionMode) GoRequested?.Invoke(); },
            beforeInvoke: () => _tanScaleSettle.Stop());
    }

    private void EmitDisplayOptions()
    {
        if (_suppressEvents)
            return;

        _prefs = _prefs with
        {
            KeepOriginals = _keepOriginalsCheck.Checked ?? false,
            ProxyDisplay = _proxyDisplayCheck.Checked ?? true,
            ShowControlPolygon = _showHullCheck.Checked ?? false,
            ShowCurvatureComb = _showCombCheck.Checked ?? false,
            CombScale = System.Math.Clamp(_combScaleStepper.Value, 0.05, 20.0),
            DragSensitivity = System.Math.Clamp(_dragSensStepper.Value, 0.0, 100.0)
        };
        DisplayOptionsChanged?.Invoke(_prefs);
    }

    /// <summary>
    /// Lightweight numeric-only update invoked on throttled viewport drag frames to avoid triggering WPF layout churn.
    /// </summary>
    public void SyncDragValuesOnly(CurveStretchState state, CurveStretchRhinoOutput? output)
    {
        _state = state;
        _suppressEvents = true;
        try
        {
            if (state.ActiveHandle is { } active)
            {
                double effU = (output?.CoreResult is { Success: true } cr &&
                               state.ActiveHandleIndex < cr.EffectiveParameters.Length)
                    ? cr.EffectiveParameters[state.ActiveHandleIndex]
                    : active.Parameter;
                _paramStepper.Value = System.Math.Clamp(effU, _paramStepper.MinValue, _paramStepper.MaxValue);

                if (active.TangentEnabled)
                {
                    double sc = System.Math.Clamp(active.TangentScale, CurveStretchSolver.MinTangentScale, CurveStretchSolver.MaxTangentScale);
                    _tanScaleStepper.Value = sc;
                    _tanScaleSlider.Value = (int)System.Math.Round(sc * 100.0);
                }
            }
        }
        finally
        {
            _suppressEvents = false;
        }

        UpdateDiagnostics(output, state);
    }

    public void SyncState(
        CurveStretchState state,
        CurveStretchPreferences prefs,
        int maxHandles,
        CurveStretchRhinoOutput? output,
        bool canUndo,
        bool canRedo)
    {
        _state = state;
        _prefs = prefs;
        _maxHandles = System.Math.Max(2, maxHandles);

        ApplyPreferencesToControls(prefs);
        ApplyStateToControls(state, output);

        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    public void UpdateUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    private void ApplyPreferencesToControls(CurveStretchPreferences prefs)
    {
        _suppressEvents = true;
        try
        {
            _keepOriginalsCheck.Checked = prefs.KeepOriginals;
            _proxyDisplayCheck.Checked = prefs.ProxyDisplay;
            _showHullCheck.Checked = prefs.ShowControlPolygon;
            _showCombCheck.Checked = prefs.ShowCurvatureComb;

            double combScale = System.Math.Clamp(prefs.CombScale, 0.05, 20.0);
            _combScaleStepper.Value = combScale;
            _combScaleSlider.Value = (int)System.Math.Clamp(System.Math.Round(combScale * 100.0), _combScaleSlider.MinValue, _combScaleSlider.MaxValue);

            double dragSens = System.Math.Clamp(prefs.DragSensitivity, 0.0, 100.0);
            _dragSensStepper.Value = dragSens;
            _dragSensSlider.Value = (int)System.Math.Round(dragSens);

            UpdateDisplayAvailability();
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    private void ApplyStateToControls(CurveStretchState state, CurveStretchRhinoOutput? output)
    {
        _suppressEvents = true;
        try
        {
            _parameterDropDown.SelectedIndex = state.ParameterMode == CurveStretchParameterMode.Floating ? 1 : 0;

            int count = state.Handles.Count;
            _handleCountLabel.Text = $"{count} / {_maxHandles}";
            _removeHandleBtn.Enabled = count > CurveStretchSolver.MinHandles;
            _addHandleBtn.Enabled = count < _maxHandles;

            RebuildActiveHandleItems(state);
            _activeHandleDropDown.SelectedIndex = System.Math.Clamp(state.ActiveHandleIndex, 0, System.Math.Max(0, count - 1));

            if (state.ActiveHandle is { } active)
            {
                (double minU, double maxU) = CurveStretchSolver.GetValidParameterBounds(state.Handles, state.ActiveHandleIndex);
                _paramStepper.MinValue = minU;
                _paramStepper.MaxValue = maxU;
                double effU = (output?.CoreResult is { Success: true } cr &&
                               state.ActiveHandleIndex < cr.EffectiveParameters.Length)
                    ? cr.EffectiveParameters[state.ActiveHandleIndex]
                    : active.Parameter;
                _paramStepper.Value = System.Math.Clamp(effU, minU, maxU);
                _paramStepper.Enabled = true;

                bool tanOn = active.TangentEnabled;
                _tangentToggleBtn.Text = tanOn ? "Tangent Off" : "Tangent On";
                _resetTangentBtn.Enabled = tanOn;
                _tanScaleSlider.Enabled = tanOn;
                _tanScaleStepper.Enabled = tanOn;
                _orientXBtn.Enabled = tanOn;
                _orientYBtn.Enabled = tanOn;
                _orientZBtn.Enabled = tanOn;
                _flipTanBtn.Enabled = tanOn;

                double sc = System.Math.Clamp(active.TangentScale, CurveStretchSolver.MinTangentScale, CurveStretchSolver.MaxTangentScale);
                _tanScaleStepper.Value = sc;
                _tanScaleSlider.Value = (int)System.Math.Round(sc * 100.0);
            }
            else
            {
                _paramStepper.Enabled = false;
                _tangentToggleBtn.Text = "Tangent On";
                _resetTangentBtn.Enabled = false;
                _tanScaleSlider.Enabled = false;
                _tanScaleStepper.Enabled = false;
                _orientXBtn.Enabled = false;
                _orientYBtn.Enabled = false;
                _orientZBtn.Enabled = false;
                _flipTanBtn.Enabled = false;
            }
        }
        finally
        {
            _suppressEvents = false;
        }

        UpdateDiagnostics(output, state);
    }

    private void RebuildActiveHandleItems(CurveStretchState state)
    {
        _activeHandleDropDown.Items.Clear();
        int count = state.Handles.Count;
        for (int i = 0; i < count; i++)
        {
            var h = state.Handles[i];
            string role = i == 0 ? "Start" : (i == count - 1 ? "End" : $"Mid {i}");
            string tanTag = h.TangentEnabled ? " [T]" : string.Empty;
            _activeHandleDropDown.Items.Add($"H{i + 1} ({role}){tanTag}");
        }
    }

    private void UpdateDisplayAvailability()
    {
        bool combOn = _showCombCheck.Checked ?? false;
        _combScaleSlider.Enabled = combOn;
        _combScaleStepper.Enabled = combOn;
    }

    private void UpdateDiagnostics(CurveStretchRhinoOutput? output, CurveStretchState state)
    {
        if (output is null || !output.Success || output.CoreResult is null || output.CoreResult.Curve is null)
        {
            _statusLabel.Text = output?.ErrorMessage ?? "Ready";
            _diagnosticsLabel.Text = string.Empty;
            _warningLabel.Visible = false;
            return;
        }

        var cr = output.CoreResult;
        var crv = cr.Curve;
        string modeText = state.ParameterMode == CurveStretchParameterMode.Floating ? "Floating" : "Locked";
        string fitText = cr.IsOverConstrained ? "Best-Fit" : "Exact";
        string actionText = _prefs.KeepOriginals ? "Copy" : "In-Place";

        _statusLabel.Text = $"Deg {crv.Degree} / {crv.Spans} Span(s) ({crv.Count} CVs) | {modeText} | {fitText} ({actionText})";
        _diagnosticsLabel.Text = $"Max Dev: {cr.MaxCurveDeviation:F4} | Max CV: {cr.MaxCvDisplacement:F4} | Pos Err: {cr.MaxPositionError:E1}";

        if (cr.IsOverConstrained)
        {
            _warningLabel.Text = $"Over-constrained ({cr.ConstraintCount} constraints / {cr.ControlPointCount} CVs): weighted best-fit active.";
            _warningLabel.Visible = true;
        }
        else
        {
            _warningLabel.Visible = false;
        }
    }
}
