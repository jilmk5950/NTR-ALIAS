using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Extend;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact modeless Alias 2026-style Control Window for Surface Extend (Along Edge, In-Place).
/// Built on <see cref="AliasControlFormBase"/> and <see cref="ControlWindowPrimitives"/>.
/// </summary>
public sealed class FreeformExtendDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 312;
    private const int BaseClientHeight = 328;
    private const int SliderResolution = 1000;
    private const double MaxShrinkFraction = 0.95;
    private const double MaxShrinkPct = -95.0;
    private const double SliderMaxPct = 200.0;
    private const double StepperMaxPct = 1000.0;

    private bool _suppressEvents;
    private bool _preSelectionMode;
    private bool _isMultiTarget;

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
            _statusLabel.Text = prompt ?? "Select natural untrimmed surface edge to extend";
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
            _continuityLabel.Visible = false;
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

    public void SetChainSelectSilent(bool enabled)
    {
        bool prev = _suppressEvents;
        _suppressEvents = true;
        _chainSelectCheck.Checked = enabled;
        _suppressEvents = prev;
    }
    private bool _allowOuterCorners;
    private double _characteristicSideLen = 10.0;
    private double _startSideLen = 10.0;
    private double _endSideLen = 10.0;
    private ExtendParameters _parameters;
    private bool _showControlPolygon;
    private double _dragSensitivity;
    private readonly SliderSettleGuard _sliderSettleGuard;

    // --- Controls ---
    private readonly CheckBox _chainSelectCheck = ControlWindowPrimitives.CreateCheckBox(
        "Chain Select",
        "Automatically chain tangent-continuous natural boundary edges of adjacent untrimmed surfaces");
    private readonly CheckBox _interContinuityCheck = ControlWindowPrimitives.CreateCheckBox(
        "Inter Continuity Check",
        "Evaluate G0/G1/G2 continuity along shared side seams between chained extended surfaces");

    private readonly RadioButton _distRadio;
    private readonly RadioButton _pctRadio;

    private readonly Slider _distanceSlider = ControlWindowPrimitives.CreateSmoothSlider(0, SliderResolution, 100);
    private readonly NumericStepper _distanceNum = ControlWindowPrimitives.CreateStepper(
        -100000.0, 100000.0, 1.0, 3, 72,
        "Signed extension/shrink distance in model units (negative shrinks up to -95%)");

    private readonly Slider _percentageSlider = ControlWindowPrimitives.CreateSmoothSlider(-950, 2000, 250);
    private readonly NumericStepper _percentageNum = ControlWindowPrimitives.CreateStepper(
        MaxShrinkPct, StepperMaxPct, 5.0, 2, 72,
        "Signed extension/shrink percentage of side edge length [-95%, +1000%]");

    private readonly CheckBox _showCvHullCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show CV Hull",
        "Display extended surface control polygons and CVs");
    private readonly Slider _dragSensSlider = ControlWindowPrimitives.CreateSmoothSlider(0, 100, 20);
    private readonly NumericStepper _dragSensNum = ControlWindowPrimitives.CreateStepper(
        0.0, 100.0, 1.0, 0, 48,
        "0 = 1:1 drag speed; higher = finer / slower control (hold Ctrl for 0.15x)");

    // --- Diagnostics Footer ---
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _diagnosticsLabel = new() { Font = ControlWindowPrimitives.DiagFont, Wrap = WrapMode.Word };
    private readonly Label _continuityLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        Wrap = WrapMode.Word,
        Visible = false
    };

    // --- Bottom Buttons ---
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo parameter change (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo parameter change (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Reset", 52, "Reset extension distance/percentage to 0");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel without modifying original surfaces (Esc)");
    private readonly Button _goBtn = ControlWindowPrimitives.CreateButton("Go", 54, "Apply extension In-Place (Enter / Space)");

    private readonly NumericStepper[] _allSteppers;
    private readonly Control[] _allSpaceControls;
    private readonly Button[] _allButtons;

    public event Action<ExtendParameters, bool>? ParametersChanged;
    public event Action<bool>? ChainSelectToggled;
    public event Action<bool, double>? DisplayOptionsChanged;
    public event Action? SliderDragCompleted;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? CancelRequested;
    public event Action? GoRequested;

    protected override IEnumerable<NumericStepper> TrackedNumericSteppers => _allSteppers;
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => _allSpaceControls;
    protected override IEnumerable<Button> TrackedButtons => _allButtons;

    public FreeformExtendDialog(
        ExtendParameters initialParameters,
        bool showControlPolygon,
        double dragSensitivity,
        double characteristicSideLen,
        double startSideLen,
        double endSideLen,
        bool isMultiTarget,
        bool allowOuterCorners)
    {
        _parameters = initialParameters;
        _showControlPolygon = showControlPolygon;
        _dragSensitivity = dragSensitivity;
        _characteristicSideLen = System.Math.Max(characteristicSideLen, 1e-4);
        _startSideLen = System.Math.Max(startSideLen, 1e-4);
        _endSideLen = System.Math.Max(endSideLen, 1e-4);
        _isMultiTarget = isMultiTarget;
        _allowOuterCorners = allowOuterCorners;
        _sliderSettleGuard = ControlWindowPrimitives.AttachSliderSettleTimer(CompleteSliderDrag);

        _distRadio = new RadioButton
        {
            Text = "Distance",
            Font = ControlWindowPrimitives.UiFont,
            ToolTip = "Specify signed extension/shrink in model units"
        };
        _pctRadio = new RadioButton(_distRadio)
        {
            Text = "Percentage",
            Font = ControlWindowPrimitives.UiFont,
            ToolTip = "Specify signed extension/shrink as a percentage of side edge arc length"
        };

        _allSteppers = [_distanceNum, _percentageNum, _dragSensNum];
        _allSpaceControls = [_chainSelectCheck, _interContinuityCheck, _distRadio, _pctRadio, _showCvHullCheck];
        _allButtons = [_undoBtn, _redoBtn, _resetBtn, _cancelBtn, _goBtn];

        Title = "Extend (Along Edge)";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;

        BuildLayout();
        WireEvents();
        SyncState(_parameters, _showControlPolygon, _dragSensitivity, _characteristicSideLen, _startSideLen, _endSideLen, _isMultiTarget, _allowOuterCorners);
        ApplyAdaptiveSizeAndLocation("Extend", BaseClientWidth, BaseClientHeight);
    }

    private void BuildLayout()
    {
        var measurementRow = new TableLayout
        {
            Spacing = new Size(8, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Measurement", 74), false),
                    new TableCell(_distRadio, false),
                    new TableCell(_pctRadio, false),
                    new TableCell(null, true))
            }
        };

        var displayRow = new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_showCvHullCheck, false),
                    new TableCell(ControlWindowPrimitives.MakeLeftLabel("Sens.", 30), false),
                    new TableCell(_dragSensSlider, true),
                    new TableCell(_dragSensNum, false))
            }
        };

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
                    new TableCell(_goBtn, false))
            }
        };

        var root = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 5,
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Selection & Continuity"),
                ControlWindowPrimitives.MakeCheckPairRow(_chainSelectCheck, _interContinuityCheck),
                ControlWindowPrimitives.MakeSectionHeader("Along Edge"),
                measurementRow,
                ControlWindowPrimitives.MakeSliderRow("Distance", _distanceSlider, _distanceNum, 66),
                ControlWindowPrimitives.MakeSliderRow("Percentage", _percentageSlider, _percentageNum, 66),
                ControlWindowPrimitives.MakeSectionHeader("Display & Control"),
                displayRow,
                ControlWindowPrimitives.CreateDivider(),
                _statusLabel,
                _diagnosticsLabel,
                _continuityLabel,
                new StackLayoutItem(null, expand: true),
                ControlWindowPrimitives.CreateDivider(),
                buttonRow
            }
        };

        Content = root;

        AttachStandardShortcuts(
            onUndo: () => UndoRequested?.Invoke(),
            onRedo: () => RedoRequested?.Invoke(),
            onCancel: () => CancelRequested?.Invoke(),
            onConfirm: () => { if (!_preSelectionMode) GoRequested?.Invoke(); },
            beforeInvoke: () => _sliderSettleGuard.Stop());

        Closed += (_, _) => _sliderSettleGuard.Dispose();
    }

    private void WireEvents()
    {
        _chainSelectCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _sliderSettleGuard.Stop();
            ChainSelectToggled?.Invoke(_chainSelectCheck.Checked == true);
        };

        _interContinuityCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _sliderSettleGuard.Stop();
            _parameters = _parameters with { InterContinuityCheck = _interContinuityCheck.Checked == true };
            ParametersChanged?.Invoke(_parameters, false);
        };

        _distRadio.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents || !_distRadio.Checked) return;
            _sliderSettleGuard.Stop();
            _parameters = _parameters with { Measurement = ExtendMeasurementMode.Distance };
            UpdateMeasurementEnableState();
            ParametersChanged?.Invoke(_parameters, false);
        };

        _pctRadio.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents || !_pctRadio.Checked) return;
            _sliderSettleGuard.Stop();
            _parameters = _parameters with { Measurement = ExtendMeasurementMode.Percentage };
            UpdateMeasurementEnableState();
            ParametersChanged?.Invoke(_parameters, false);
        };

        _distanceSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            double dist = SliderIntToDistance(_distanceSlider.Value);
            ApplyDistanceEdit(dist, isDragging: true);
            _sliderSettleGuard.NotifyDragTick();
        };
        _distanceSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();

        _distanceNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _sliderSettleGuard.Stop();
            ApplyDistanceEdit(_distanceNum.Value, isDragging: false);
        };

        _percentageSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            double pct = _percentageSlider.Value / 10.0;
            ApplyPercentageEdit(pct, isDragging: true);
            _sliderSettleGuard.NotifyDragTick();
        };
        _percentageSlider.MouseUp += (_, _) => _sliderSettleGuard.CompleteNow();

        _percentageNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _sliderSettleGuard.Stop();
            ApplyPercentageEdit(_percentageNum.Value, isDragging: false);
        };

        _showCvHullCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _showControlPolygon = _showCvHullCheck.Checked == true;
            DisplayOptionsChanged?.Invoke(_showControlPolygon, _dragSensitivity);
        };

        _dragSensSlider.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _dragSensitivity = _dragSensSlider.Value;
            _suppressEvents = true;
            _dragSensNum.Value = _dragSensitivity;
            _suppressEvents = false;
            DisplayOptionsChanged?.Invoke(_showControlPolygon, _dragSensitivity);
        };

        _dragSensNum.ValueChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _dragSensitivity = System.Math.Clamp(_dragSensNum.Value, 0.0, 100.0);
            _suppressEvents = true;
            _dragSensSlider.Value = (int)System.Math.Round(_dragSensitivity);
            _suppressEvents = false;
            DisplayOptionsChanged?.Invoke(_showControlPolygon, _dragSensitivity);
        };

        _undoBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); UndoRequested?.Invoke(); };
        _redoBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); RedoRequested?.Invoke(); };
        _resetBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); ResetRequested?.Invoke(); };
        _cancelBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); CancelRequested?.Invoke(); };
        _goBtn.Click += (_, _) => { _sliderSettleGuard.Stop(); GoRequested?.Invoke(); };
    }

    public void SyncState(
        ExtendParameters parameters,
        bool showControlPolygon,
        double dragSensitivity,
        double characteristicSideLen,
        double startSideLen,
        double endSideLen,
        bool isMultiTarget,
        bool allowOuterCorners)
    {
        _parameters = parameters;
        _showControlPolygon = showControlPolygon;
        _dragSensitivity = System.Math.Clamp(dragSensitivity, 0.0, 100.0);
        _characteristicSideLen = System.Math.Max(characteristicSideLen, 1e-4);
        _startSideLen = System.Math.Max(startSideLen, 1e-4);
        _endSideLen = System.Math.Max(endSideLen, 1e-4);
        _isMultiTarget = isMultiTarget;
        _allowOuterCorners = allowOuterCorners;

        _suppressEvents = true;
        try
        {
            _chainSelectCheck.Checked = parameters.ChainSelect;
            _interContinuityCheck.Checked = parameters.InterContinuityCheck;
            _interContinuityCheck.Enabled = _isMultiTarget;
            _interContinuityCheck.ToolTip = _isMultiTarget
                ? "Evaluate G0/G1/G2 continuity along shared side seams between chained extended surfaces"
                : "Requires 2 or more chained surfaces (enable Chain Select on tangent-continuous edges)";

            _distRadio.Checked = parameters.Measurement == ExtendMeasurementMode.Distance;
            _pctRadio.Checked = parameters.Measurement == ExtendMeasurementMode.Percentage;

            double refSide = GetActiveReferenceSideLength(parameters.ActiveHandle);
            double minDist = -MaxShrinkFraction * refSide;
            _distanceNum.MinValue = System.Math.Round(minDist, 3);
            _distanceNum.MaxValue = 100000.0;
            _distanceNum.Increment = System.Math.Max(System.Math.Round(_characteristicSideLen * 0.02, 3), 0.01);

            double activeDist = GetActiveHandleDistance(parameters);
            double activePct = GetActiveHandlePercentage(parameters);

            _distanceNum.Value = System.Math.Clamp(activeDist, _distanceNum.MinValue, _distanceNum.MaxValue);
            _distanceSlider.Value = DistanceToSliderInt(activeDist);

            _percentageNum.Value = System.Math.Clamp(activePct, MaxShrinkPct, StepperMaxPct);
            _percentageSlider.Value = (int)System.Math.Round(System.Math.Clamp(activePct, MaxShrinkPct, SliderMaxPct) * 10.0);

            _showCvHullCheck.Checked = _showControlPolygon;
            _dragSensSlider.Value = (int)System.Math.Round(_dragSensitivity);
            _dragSensNum.Value = _dragSensitivity;

            UpdateMeasurementEnableState();
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    /// <summary>
    /// Lightweight numeric/slider sync used during throttled viewport handle drags so WPF does not
    /// re-layout MinValue/MaxValue/Increment/ToolTip/Enabled properties on every frame.
    /// </summary>
    public void SyncDragValuesOnly(ExtendParameters parameters)
    {
        _parameters = parameters;
        _suppressEvents = true;
        try
        {
            double activeDist = GetActiveHandleDistance(parameters);
            double activePct = GetActiveHandlePercentage(parameters);
            _distanceNum.Value = System.Math.Clamp(activeDist, _distanceNum.MinValue, _distanceNum.MaxValue);
            _distanceSlider.Value = DistanceToSliderInt(activeDist);
            _percentageNum.Value = System.Math.Clamp(activePct, MaxShrinkPct, StepperMaxPct);
            _percentageSlider.Value = (int)System.Math.Round(System.Math.Clamp(activePct, MaxShrinkPct, SliderMaxPct) * 10.0);
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    public void UpdateUndoRedoState(bool canUndo, bool canRedo)
    {
        _undoBtn.Enabled = canUndo;
        _redoBtn.Enabled = canRedo;
    }

    public void UpdateDiagnostics(ExtendSolveOutput? output, ExtendParameters parameters)
    {
        if (output is null || !output.Success || output.Targets.Count == 0)
        {
            _statusLabel.Text = "Extend failed";
            _statusLabel.TextColor = Color.FromArgb(220, 60, 50);
            _diagnosticsLabel.Text = output?.ErrorMessage ?? "Unable to solve extension.";
            _continuityLabel.Visible = false;
            return;
        }

        string handleName = parameters.ActiveHandle switch
        {
            ExtendActiveHandle.Start when output.AllowOuterCornerHandles => "Start",
            ExtendActiveHandle.End when output.AllowOuterCornerHandles => "End",
            _ => "Mid"
        };

        var primary = output.Targets[0];
        var srf = primary.CoreResult.Surface!;
        string targetTag = output.Targets.Count > 1 ? $"{output.Targets.Count} surfaces" : "1 surface";
        _statusLabel.Text = $"Handle: {handleName} · {targetTag}";
        _statusLabel.TextColor = SystemColors.ControlText;

        string valuesLine = parameters.Measurement == ExtendMeasurementMode.Percentage
            ? $"P0={primary.CoreResult.AppliedStartPercentage:+0.00;-0.00;0.00}%  P1={primary.CoreResult.AppliedEndPercentage:+0.00;-0.00;0.00}%"
            : $"L0={primary.CoreResult.AppliedStartDistance:+0.000;-0.000;0.000}  L1={primary.CoreResult.AppliedEndDistance:+0.000;-0.000;0.000}";

        _diagnosticsLabel.Text = $"{valuesLine} | U(deg {srf.UDegree}, sp {srf.USpans}) V(deg {srf.VDegree}, sp {srf.VSpans})";

        if (parameters.InterContinuityCheck && output.Targets.Count >= 2)
        {
            _continuityLabel.Visible = true;
            if (output.SeamResults.Count == 0)
            {
                _continuityLabel.Text = "Inter Continuity: no shared side seams detected.";
                _continuityLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            }
            else
            {
                int passCount = 0;
                double maxG0 = 0.0;
                double maxG1 = 0.0;
                double maxG2 = 0.0;
                foreach (var seam in output.SeamResults)
                {
                    if (seam.PassedOverall) passCount++;
                    if (seam.Metrics.MaxPositionError > maxG0) maxG0 = seam.Metrics.MaxPositionError;
                    if (seam.Metrics.MaxTangentAngleDeg > maxG1) maxG1 = seam.Metrics.MaxTangentAngleDeg;
                    if (seam.Metrics.MaxCurvatureAliasError > maxG2) maxG2 = seam.Metrics.MaxCurvatureAliasError;
                }

                bool allPassed = passCount == output.SeamResults.Count;
                _continuityLabel.Text =
                    $"Seams {passCount}/{output.SeamResults.Count} OK | G0={maxG0:F4}, G1={maxG1:F2}°, G2={maxG2:F3}";
                _continuityLabel.TextColor = allPassed
                    ? Color.FromArgb(40, 175, 85)
                    : Color.FromArgb(205, 160, 15);
            }
        }
        else
        {
            _continuityLabel.Visible = false;
        }
    }

    private void ApplyDistanceEdit(double value, bool isDragging)
    {
        double minD0 = -MaxShrinkFraction * _startSideLen;
        double minD1 = -MaxShrinkFraction * _endSideLen;
        ExtendActiveHandle h = _allowOuterCorners ? _parameters.ActiveHandle : ExtendActiveHandle.Middle;

        double d0, d1;
        if (h == ExtendActiveHandle.Start)
        {
            d1 = _parameters.EndDistance;
            d0 = System.Math.Max(value, minD0);
        }
        else if (h == ExtendActiveHandle.End)
        {
            d0 = _parameters.StartDistance;
            d1 = System.Math.Max(value, minD1);
        }
        else if (!_allowOuterCorners)
        {
            double clamped = System.Math.Max(value, System.Math.Max(minD0, minD1));
            d0 = clamped;
            d1 = clamped;
        }
        else
        {
            // Preserve existing slant when adjusting Distance with the Middle handle active.
            double curMid = 0.5 * (_parameters.StartDistance + _parameters.EndDistance);
            double delta = value - curMid;
            double minDelta = System.Math.Max(minD0 - _parameters.StartDistance, minD1 - _parameters.EndDistance);
            delta = System.Math.Max(delta, minDelta);
            d0 = _parameters.StartDistance + delta;
            d1 = _parameters.EndDistance + delta;
        }

        d0 = System.Math.Round(d0, 3);
        d1 = System.Math.Round(d1, 3);
        double p0 = System.Math.Round(System.Math.Clamp((d0 / _startSideLen) * 100.0, MaxShrinkPct, StepperMaxPct), 2);
        double p1 = System.Math.Round(System.Math.Clamp((d1 / _endSideLen) * 100.0, MaxShrinkPct, StepperMaxPct), 2);

        _parameters = _parameters with
        {
            Measurement = ExtendMeasurementMode.Distance,
            StartDistance = d0,
            EndDistance = d1,
            StartPercentage = p0,
            EndPercentage = p1
        };

        _suppressEvents = true;
        try
        {
            double activeDist = GetActiveHandleDistance(_parameters);
            double activePct = GetActiveHandlePercentage(_parameters);
            _distanceNum.Value = System.Math.Clamp(activeDist, _distanceNum.MinValue, _distanceNum.MaxValue);
            _distanceSlider.Value = DistanceToSliderInt(activeDist);
            _percentageNum.Value = System.Math.Clamp(activePct, MaxShrinkPct, StepperMaxPct);
            _percentageSlider.Value = (int)System.Math.Round(System.Math.Clamp(activePct, MaxShrinkPct, SliderMaxPct) * 10.0);
        }
        finally
        {
            _suppressEvents = false;
        }

        ParametersChanged?.Invoke(_parameters, isDragging);
    }

    private void ApplyPercentageEdit(double value, bool isDragging)
    {
        ExtendActiveHandle h = _allowOuterCorners ? _parameters.ActiveHandle : ExtendActiveHandle.Middle;

        double p0, p1;
        if (h == ExtendActiveHandle.Start)
        {
            p1 = _parameters.EndPercentage;
            p0 = System.Math.Clamp(value, MaxShrinkPct, StepperMaxPct);
        }
        else if (h == ExtendActiveHandle.End)
        {
            p0 = _parameters.StartPercentage;
            p1 = System.Math.Clamp(value, MaxShrinkPct, StepperMaxPct);
        }
        else if (!_allowOuterCorners)
        {
            double clamped = System.Math.Clamp(value, MaxShrinkPct, StepperMaxPct);
            p0 = clamped;
            p1 = clamped;
        }
        else
        {
            // Preserve existing slant when adjusting Percentage with the Middle handle active.
            double curMid = 0.5 * (_parameters.StartPercentage + _parameters.EndPercentage);
            double delta = value - curMid;
            double minDelta = System.Math.Max(MaxShrinkPct - _parameters.StartPercentage, MaxShrinkPct - _parameters.EndPercentage);
            double maxDelta = System.Math.Min(StepperMaxPct - _parameters.StartPercentage, StepperMaxPct - _parameters.EndPercentage);
            delta = System.Math.Clamp(delta, minDelta, maxDelta);
            p0 = _parameters.StartPercentage + delta;
            p1 = _parameters.EndPercentage + delta;
        }

        p0 = System.Math.Round(p0, 2);
        p1 = System.Math.Round(p1, 2);
        double d0 = System.Math.Round((p0 * 0.01) * _startSideLen, 3);
        double d1 = System.Math.Round((p1 * 0.01) * _endSideLen, 3);

        _parameters = _parameters with
        {
            Measurement = ExtendMeasurementMode.Percentage,
            StartPercentage = p0,
            EndPercentage = p1,
            StartDistance = d0,
            EndDistance = d1
        };

        _suppressEvents = true;
        try
        {
            double activeDist = GetActiveHandleDistance(_parameters);
            double activePct = GetActiveHandlePercentage(_parameters);
            _percentageNum.Value = System.Math.Clamp(activePct, MaxShrinkPct, StepperMaxPct);
            _percentageSlider.Value = (int)System.Math.Round(System.Math.Clamp(activePct, MaxShrinkPct, SliderMaxPct) * 10.0);
            _distanceNum.Value = System.Math.Clamp(activeDist, _distanceNum.MinValue, _distanceNum.MaxValue);
            _distanceSlider.Value = DistanceToSliderInt(activeDist);
        }
        finally
        {
            _suppressEvents = false;
        }

        ParametersChanged?.Invoke(_parameters, isDragging);
    }

    private void UpdateMeasurementEnableState()
    {
        bool isDist = _parameters.Measurement == ExtendMeasurementMode.Distance;
        _distanceSlider.Enabled = isDist;
        _distanceNum.Enabled = isDist;
        _percentageSlider.Enabled = !isDist;
        _percentageNum.Enabled = !isDist;
    }

    private void CompleteSliderDrag()
    {
        SliderDragCompleted?.Invoke();
    }

    private double GetActiveReferenceSideLength(ExtendActiveHandle handle)
    {
        if (!_allowOuterCorners)
            return _characteristicSideLen;

        return handle switch
        {
            ExtendActiveHandle.Start => _startSideLen,
            ExtendActiveHandle.End => _endSideLen,
            _ => _characteristicSideLen
        };
    }

    private double GetActiveHandleDistance(ExtendParameters p)
    {
        if (!_allowOuterCorners)
            return 0.5 * (p.StartDistance + p.EndDistance);

        return p.ActiveHandle switch
        {
            ExtendActiveHandle.Start => p.StartDistance,
            ExtendActiveHandle.End => p.EndDistance,
            _ => 0.5 * (p.StartDistance + p.EndDistance)
        };
    }

    private double GetActiveHandlePercentage(ExtendParameters p)
    {
        if (!_allowOuterCorners)
            return 0.5 * (p.StartPercentage + p.EndPercentage);

        return p.ActiveHandle switch
        {
            ExtendActiveHandle.Start => p.StartPercentage,
            ExtendActiveHandle.End => p.EndPercentage,
            _ => 0.5 * (p.StartPercentage + p.EndPercentage)
        };
    }

    private (double Min, double Max) GetDistanceSliderRange()
    {
        double refSide = GetActiveReferenceSideLength(_parameters.ActiveHandle);
        return (-MaxShrinkFraction * refSide, 2.0 * refSide);
    }

    private double SliderIntToDistance(int sliderVal)
    {
        var (minD, maxD) = GetDistanceSliderRange();
        double t = System.Math.Clamp((double)sliderVal / SliderResolution, 0.0, 1.0);
        return minD + t * (maxD - minD);
    }

    private int DistanceToSliderInt(double dist)
    {
        var (minD, maxD) = GetDistanceSliderRange();
        if (maxD - minD <= 1e-12)
            return 0;
        double t = System.Math.Clamp((dist - minD) / (maxD - minD), 0.0, 1.0);
        return (int)System.Math.Round(t * SliderResolution);
    }
}
