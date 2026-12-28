using System;
using System.Collections.Generic;
using System.Globalization;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.SymmetricModeling;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;

namespace FreeformBlend.Rhino.UI;

/// <summary>
/// Compact Alias-style modeless floating Control Window for <c>FreeformSymmetricModeling</c>
/// and <c>FreeformSymmetricModelingEdit</c>, matching the standard pinned single-row footer
/// (<c>↶</c> <c>↷</c> <c>Defaults</c> | <c>Cancel</c> <c>Apply/Update</c>).
/// </summary>
public sealed class FreeformSymmetricModelingDialog : AliasControlFormBase
{
    private const int BaseClientWidth = 320;
    private const int BaseClientHeight = 340;

    private readonly bool _isEditMode;
    private bool _hasAnySurface;
    private bool _suppressEvents;
    private bool _preSelectionMode;

    public bool IsPreSelectionMode => _preSelectionMode;

    public void SetPreSelectionMode(bool active, string? prompt = null)
    {
        _preSelectionMode = active;
        _applyBtn.Enabled = !active;
        _undoBtn.Enabled = !active && _undoBtn.Enabled;
        _redoBtn.Enabled = !active && _redoBtn.Enabled;
        _twoPointsBtn.Enabled = !active;
        _threePointsBtn.Enabled = !active;
        _pickPlaneBtn.Enabled = !active;

        if (active)
        {
            _statusLabel.TextColor = ControlWindowPrimitives.PreSelectionStatusColor;
            _statusLabel.Text = prompt ?? "Select open curve(s) or single-face surface(s), Enter to continue";
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _diagnosticsLabel.Text = ControlWindowPrimitives.PreSelectionHintText;
        }
        else
        {
            _statusLabel.TextColor = SystemColors.ControlText;
            _diagnosticsLabel.TextColor = ControlWindowPrimitives.MutedTextColor;
            _twoPointsBtn.Enabled = true;
            _threePointsBtn.Enabled = true;
            _pickPlaneBtn.Enabled = true;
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

    public void UpdateHasAnySurface(bool hasAnySurface)
    {
        _hasAnySurface = hasAnySurface;
        _surfaceAxisRow.Visible = hasAnySurface;
    }

    private readonly DropDown _planeModeDrop = ControlWindowPrimitives.CreateCompactDropDown(
        "World XZ (Y=0)",
        "World YZ (X=0)",
        "World XY (Z=0)",
        "CPlane",
        "2 Points Axis",
        "3 Points Plane",
        "Picked Plane");

    private readonly Button _twoPointsBtn = ControlWindowPrimitives.CreateButton(
        "2 Points", -1, "Define symmetry axis by picking 2 points (perpendicular to active CPlane)");
    private readonly Button _threePointsBtn = ControlWindowPrimitives.CreateButton(
        "3 Points", -1, "Define arbitrary 3D symmetry plane by picking 3 points");
    private readonly Button _pickPlaneBtn = ControlWindowPrimitives.CreateButton(
        "Pick Plane", -1, "Pick an existing planar surface or Brep face (live-tracked)");

    private readonly Label _planeReadoutLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        Wrap = WrapMode.Word
    };

    private readonly Button _flipMasterBtn = ControlWindowPrimitives.CreateButton(
        "Flip Master Side (Start)", -1, "Reverse which side drives initial symmetrization");

    private readonly DropDown _surfaceAxisDrop = ControlWindowPrimitives.CreateCompactDropDown(
        "Auto", "U Direction", "V Direction");
    private readonly Control _surfaceAxisRow;

    private readonly CheckBox _createHistoryCheck = ControlWindowPrimitives.CreateCheckBox(
        "Create History", "Maintain live bidirectional CV mirroring after commit");
    private readonly CheckBox _planeFollowsCheck = ControlWindowPrimitives.CreateCheckBox(
        "Plane Follows Object", "Transform symmetry plane with whole-object rigid Move/Rotate");
    private readonly CheckBox _showPlaneCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Plane", "Display translucent symmetry plane in viewport");
    private readonly CheckBox _showHullCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show CV Hull", "Display Master (cyan) vs. Slave (orange) CV hull");
    private readonly CheckBox _showGhostCheck = ControlWindowPrimitives.CreateCheckBox(
        "Show Original Ghost", "Overlay original unsymmetrized control hull in green");

    private readonly Button _removeSymBtn = ControlWindowPrimitives.CreateButton(
        "Remove Symmetry History", -1, "Strip symmetry history from selected object(s) without altering geometry");

    // --- Pinned Footer (matching FreeformSymmetryAlign / FreeformAlign standard) ---
    private readonly Label _statusLabel = new() { Font = ControlWindowPrimitives.BoldFont };
    private readonly Label _diagnosticsLabel = new()
    {
        Font = ControlWindowPrimitives.DiagFont,
        TextColor = ControlWindowPrimitives.MutedTextColor,
        Wrap = WrapMode.Word
    };
    private readonly Button _undoBtn = ControlWindowPrimitives.CreateButton("↶", 26, "Undo (Ctrl+Z)");
    private readonly Button _redoBtn = ControlWindowPrimitives.CreateButton("↷", 26, "Redo (Ctrl+Y)");
    private readonly Button _resetBtn = ControlWindowPrimitives.CreateButton("Defaults", 56, "Reset parameters to factory defaults");
    private readonly Button _cancelBtn = ControlWindowPrimitives.CreateButton("Cancel", 54, "Cancel without modifying original (Esc)");
    private readonly Button _applyBtn = ControlWindowPrimitives.CreateButton("Apply", 58, "Commit symmetric modeling (Enter / Space)");

    public event Action<SymmetricModelingParameters, bool, bool, bool, bool>? OptionsChanged;
    public event Action? PickTwoPointsRequested;
    public event Action? PickThreePointsRequested;
    public event Action? PickPlaneRequested;
    public event Action? FlipMasterSideRequested;
    public event Action? UndoRequested;
    public event Action? RedoRequested;
    public event Action? ResetRequested;
    public event Action? RemoveSymmetryRequested;
    public event Action? RevertRequested;
    public event Action? ApplyRequested;

    protected override IEnumerable<DropDown> TrackedDropDowns => new[] { _planeModeDrop, _surfaceAxisDrop };
    protected override IEnumerable<Control> TrackedSpaceConsumingControls => new Control[]
    {
        _createHistoryCheck, _planeFollowsCheck, _showPlaneCheck, _showHullCheck, _showGhostCheck
    };
    protected override IEnumerable<Button> TrackedButtons => new[]
    {
        _twoPointsBtn, _threePointsBtn, _pickPlaneBtn, _flipMasterBtn,
        _removeSymBtn, _undoBtn, _redoBtn, _resetBtn, _cancelBtn, _applyBtn
    };

    private SymmetricModelingParameters _currentParams;

    public FreeformSymmetricModelingDialog(
        SymmetricModelingDefinition initialDef,
        bool hasAnySurface,
        bool isEditMode)
    {
        _isEditMode = isEditMode;
        _hasAnySurface = hasAnySurface;
        _currentParams = initialDef.Parameters with { };

        Title = isEditMode ? "Symmetric Modeling (Edit)" : "Symmetric Modeling";
        _applyBtn.Text = isEditMode ? "Update" : "Apply";
        _undoBtn.Enabled = false;
        _redoBtn.Enabled = false;

        _surfaceAxisRow = ControlWindowPrimitives.MakeLabeledRow("Surface Axis", _surfaceAxisDrop, 78);
        _surfaceAxisRow.Visible = _hasAnySurface;
        _removeSymBtn.Visible = _isEditMode;

        BuildLayout();
        WireEvents();
        SyncFromState(initialDef, null);

        int height = BaseClientHeight
            + (_hasAnySurface ? 24 : 0)
            + (_isEditMode ? 28 : 0);
        ApplyAdaptiveSizeAndLocation("SymmetricModeling", BaseClientWidth, height);
    }

    private void BuildLayout()
    {
        var pickRow = new TableLayout
        {
            Spacing = new Size(4, 0),
            Rows =
            {
                new TableRow(
                    new TableCell(_twoPointsBtn, true),
                    new TableCell(_threePointsBtn, true),
                    new TableCell(_pickPlaneBtn, true))
            }
        };

        var body = new StackLayout
        {
            Orientation = Orientation.Vertical,
            HorizontalContentAlignment = HorizontalAlignment.Stretch,
            Spacing = 5,
            Padding = new Padding(2, 2, 2, 4),
            Items =
            {
                ControlWindowPrimitives.MakeSectionHeader("Symmetry Plane"),
                ControlWindowPrimitives.MakeLabeledRow("Plane", _planeModeDrop, 56),
                pickRow,
                _planeReadoutLabel,

                ControlWindowPrimitives.MakeSectionHeader("Symmetry Controls"),
                _flipMasterBtn,
                _surfaceAxisRow,

                ControlWindowPrimitives.MakeSectionHeader("Control Options"),
                ControlWindowPrimitives.MakeCheckPairRow(_createHistoryCheck, _planeFollowsCheck),
                ControlWindowPrimitives.MakeCheckPairRow(_showPlaneCheck, _showHullCheck),
                _showGhostCheck
            }
        };

        if (_isEditMode)
            body.Items.Add(_removeSymBtn);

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
                    new TableCell(_applyBtn, false))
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
                new TableRow(new TableCell(ControlWindowPrimitives.CreateVerticalScrollable(body), true)) { ScaleHeight = true },
                new TableRow(new TableCell(footer, true)) { ScaleHeight = false }
            }
        };
    }

    public void SyncFromState(
        SymmetricModelingDefinition def,
        SymmetricModelingBatchOutput? output,
        bool canUndo = false,
        bool canRedo = false)
    {
        _suppressEvents = true;
        try
        {
            _currentParams = def.Parameters with { };
            _planeModeDrop.SelectedIndex = System.Math.Clamp((int)def.Parameters.PlaneMode, 0, 6);
            _surfaceAxisDrop.SelectedIndex = System.Math.Clamp((int)def.Parameters.SurfaceAxis, 0, 2);
            _createHistoryCheck.Checked = def.CreateHistory;

            bool isPickedPlane = def.Parameters.PlaneMode == SymmetricPlaneMode.PickedPlane;
            _planeFollowsCheck.Enabled = !isPickedPlane;
            _planeFollowsCheck.Checked = !isPickedPlane && def.Parameters.PlaneFollowsObject;
            _planeFollowsCheck.ToolTip = isPickedPlane
                ? "Disabled when linked to an existing document plane (tracks reference plane automatically)"
                : "Transform symmetry plane with whole-object rigid Move/Rotate";

            _showPlaneCheck.Checked = def.ShowSymmetryPlane;
            _showHullCheck.Checked = def.ShowControlHull;
            _showGhostCheck.Checked = def.ShowOriginalGhost;

            string sideLabel = def.Parameters.MasterSide == SymmetryMasterSide.Start ? "Start" : "End";
            _flipMasterBtn.Text = $"Flip Master Side ({sideLabel})";

            SymmetryPlaneSpec plane = output?.ResolvedPlane ?? def.Parameters.CustomPlane;
            Vec3 n = plane.UnitNormal();
            string linkedTag = isPickedPlane && def.PlaneObjectId != Guid.Empty ? " [Linked]" : string.Empty;
            _planeReadoutLabel.Text = string.Format(
                CultureInfo.InvariantCulture,
                "Origin ({0:0.##}, {1:0.##}, {2:0.##}) | N ({3:0.##}, {4:0.##}, {5:0.##}){6}",
                plane.Origin.X, plane.Origin.Y, plane.Origin.Z,
                n.X, n.Y, n.Z,
                linkedTag);

            if (output is not null)
            {
                int total = output.Items.Count;
                _statusLabel.Text = output.AllAlreadySymmetric
                    ? $"Symmetric ({total} object{(total == 1 ? "" : "s")})"
                    : $"Previewing {total} object{(total == 1 ? "" : "s")}";
                string devText = output.AllAlreadySymmetric
                    ? "Already symmetric within model tolerance"
                    : string.Format(CultureInfo.InvariantCulture, "Max CV Deviation: {0:0.####}", output.MaxCvDeviation);
                string trimNote = output.AnyTrimDropped ? " (trim fallback)" : string.Empty;
                _diagnosticsLabel.Text = devText + trimNote;
            }
            else
            {
                _statusLabel.Text = "Ready";
                _diagnosticsLabel.Text = string.Empty;
            }

            _undoBtn.Enabled = canUndo;
            _redoBtn.Enabled = canRedo;
        }
        finally
        {
            _suppressEvents = false;
        }
    }

    private void WireEvents()
    {
        _planeModeDrop.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            var mode = (SymmetricPlaneMode)System.Math.Clamp(_planeModeDrop.SelectedIndex, 0, 6);
            if (mode == SymmetricPlaneMode.TwoPoints)
            {
                PickTwoPointsRequested?.Invoke();
                return;
            }
            if (mode == SymmetricPlaneMode.ThreePoints)
            {
                PickThreePointsRequested?.Invoke();
                return;
            }
            if (mode == SymmetricPlaneMode.PickedPlane)
            {
                PickPlaneRequested?.Invoke();
                return;
            }

            _currentParams = _currentParams with
            {
                PlaneMode = mode,
                HasAxisPoints = false
            };
            EmitOptionsChanged();
        };

        _twoPointsBtn.Click += (_, _) => PickTwoPointsRequested?.Invoke();
        _threePointsBtn.Click += (_, _) => PickThreePointsRequested?.Invoke();
        _pickPlaneBtn.Click += (_, _) => PickPlaneRequested?.Invoke();
        _flipMasterBtn.Click += (_, _) => FlipMasterSideRequested?.Invoke();

        _surfaceAxisDrop.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _currentParams = _currentParams with
            {
                SurfaceAxis = (SymmetryAxisDirection)System.Math.Clamp(_surfaceAxisDrop.SelectedIndex, 0, 2)
            };
            EmitOptionsChanged();
        };

        _createHistoryCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitOptionsChanged(); };
        _planeFollowsCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _currentParams = _currentParams with { PlaneFollowsObject = _planeFollowsCheck.Checked == true };
            EmitOptionsChanged();
        };
        _showPlaneCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitOptionsChanged(); };
        _showHullCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitOptionsChanged(); };
        _showGhostCheck.CheckedChanged += (_, _) => { if (!_suppressEvents) EmitOptionsChanged(); };

        _undoBtn.Click += (_, _) => UndoRequested?.Invoke();
        _redoBtn.Click += (_, _) => RedoRequested?.Invoke();
        _resetBtn.Click += (_, _) => ResetRequested?.Invoke();
        _removeSymBtn.Click += (_, _) => RemoveSymmetryRequested?.Invoke();
        _cancelBtn.Click += (_, _) => RevertRequested?.Invoke();
        _applyBtn.Click += (_, _) => ApplyRequested?.Invoke();

        AttachStandardShortcuts(
            onUndo: () => UndoRequested?.Invoke(),
            onRedo: () => RedoRequested?.Invoke(),
            onCancel: () => RevertRequested?.Invoke(),
            onConfirm: () => { if (!_preSelectionMode) ApplyRequested?.Invoke(); });
    }

    private void EmitOptionsChanged()
    {
        OptionsChanged?.Invoke(
            _currentParams with { },
            _createHistoryCheck.Checked == true,
            _showPlaneCheck.Checked == true,
            _showHullCheck.Checked == true,
            _showGhostCheck.Checked == true);
    }
}
