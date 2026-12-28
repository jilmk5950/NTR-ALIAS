using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using FreeformBlend.Core.Align;
using FreeformBlend.Core.Math;
using FreeformBlend.Core.Models;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Shared projection-vector resolver, interactive 2-point vector picker, and reusable compact Eto
/// <see cref="VectorOptionsPanel"/> used by Curve Align (P1-C) and Surface Project/Vector Align (P1-A).
/// </summary>
public static class AlignVectorHelper
{
    /// <summary>
    /// Resolves an <see cref="AlignVectorSpec"/> into a unit world-space <see cref="Vector3d"/>.
    /// For <see cref="AlignVectorMode.View"/>, uses <paramref name="spec"/>'s captured <c>CustomDirection</c>
    /// when <paramref name="preferSavedViewDirection"/> is true and valid (so History replay stays deterministic
    /// across camera orbits), otherwise reads the active viewport's <c>CameraDirection</c>.
    /// </summary>
    public static bool TryResolveVector(
        RhinoDoc? doc,
        RhinoViewport? viewport,
        AlignVectorSpec spec,
        out Vector3d unitDir,
        bool preferSavedViewDirection = false)
    {
        unitDir = Vector3d.Unset;
        RhinoViewport? vp = viewport ?? doc?.Views.ActiveView?.ActiveViewport;

        switch (spec.Mode)
        {
            case AlignVectorMode.View:
            {
                if (preferSavedViewDirection)
                {
                    if (TryToUnitVector(spec.SavedViewDirection, out unitDir))
                        return true;
                    // Backwards-compatibility fallback for definitions saved before SavedViewDirection existed.
                    if (TryToUnitVector(spec.CustomDirection, out unitDir))
                        return true;
                }

                if (vp is not null)
                {
                    Vector3d cam = vp.CameraDirection;
                    if (cam.IsValid && cam.Unitize())
                    {
                        unitDir = cam;
                        return true;
                    }
                }

                return TryToUnitVector(spec.SavedViewDirection, out unitDir)
                    || TryToUnitVector(spec.CustomDirection, out unitDir);
            }

            case AlignVectorMode.X:
                unitDir = ResolveAxis(vp, spec.RespectCPlane, axisIndex: 0);
                return unitDir.IsValid && unitDir.Unitize();

            case AlignVectorMode.Y:
                unitDir = ResolveAxis(vp, spec.RespectCPlane, axisIndex: 1);
                return unitDir.IsValid && unitDir.Unitize();

            case AlignVectorMode.Z:
                unitDir = ResolveAxis(vp, spec.RespectCPlane, axisIndex: 2);
                return unitDir.IsValid && unitDir.Unitize();

            case AlignVectorMode.Picked:
                return TryToUnitVector(spec.CustomDirection, out unitDir);

            case AlignVectorMode.Normal:
            default:
                return false;
        }
    }

    /// <summary>Captures the active viewport's unit camera view direction into a Core <see cref="Vec3"/>.</summary>
    public static bool TryCaptureActiveViewDirection(RhinoDoc? doc, out Vec3 viewDir)
    {
        viewDir = default;
        RhinoViewport? vp = doc?.Views.ActiveView?.ActiveViewport;
        if (vp is null)
            return false;

        Vector3d cam = vp.CameraDirection;
        if (!cam.IsValid || !cam.Unitize())
            return false;

        viewDir = new Vec3(cam.X, cam.Y, cam.Z);
        return true;
    }

    /// <summary>
    /// Prompts the user to pick two 3D points in Rhino to define a custom unit projection vector.
    /// Non-destructive and safe to call from a modeless Control Window button.
    /// </summary>
    public static bool TryPickDirectionInteractive(RhinoDoc doc, out Vector3d pickedDir)
    {
        pickedDir = Vector3d.Unset;
        if (doc is null)
            return false;

        using var gp1 = new GetPoint();
        gp1.SetCommandPrompt("Pick projection vector start point");
        gp1.AcceptNothing(false);
        if (gp1.Get() != GetResult.Point)
            return false;

        Point3d p0 = gp1.Point();

        using var gp2 = new GetPoint();
        gp2.SetCommandPrompt("Pick projection vector end point");
        gp2.SetBasePoint(p0, showDistanceInStatusBar: true);
        gp2.DrawLineFromPoint(p0, showDistanceInStatusBar: true);
        gp2.AcceptNothing(false);
        if (gp2.Get() != GetResult.Point)
            return false;

        Point3d p1 = gp2.Point();
        Vector3d v = p1 - p0;
        if (!v.IsValid || !v.Unitize())
        {
            RhinoApp.WriteLine("FreeformAlign: Picked points are coincident; vector unchanged.");
            return false;
        }

        pickedDir = v;
        return true;
    }

    public static string FormatVector(Vector3d v) =>
        v.IsValid ? $"({v.X:F2}, {v.Y:F2}, {v.Z:F2})" : "(unset)";

    private static Vector3d ResolveAxis(RhinoViewport? vp, bool respectCPlane, int axisIndex)
    {
        if (respectCPlane && vp is not null)
        {
            Plane cp = vp.ConstructionPlane();
            if (cp.IsValid)
            {
                return axisIndex switch
                {
                    0 => cp.XAxis,
                    1 => cp.YAxis,
                    _ => cp.ZAxis
                };
            }
        }

        return axisIndex switch
        {
            0 => Vector3d.XAxis,
            1 => Vector3d.YAxis,
            _ => Vector3d.ZAxis
        };
    }

    private static bool TryToUnitVector(Vec3 v, out Vector3d unitDir)
    {
        var rv = new Vector3d(v.X, v.Y, v.Z);
        if (rv.IsValid && rv.Unitize())
        {
            unitDir = rv;
            return true;
        }

        unitDir = Vector3d.Unset;
        return false;
    }
}

/// <summary>
/// Reusable compact 8pt Eto panel for configuring <see cref="AlignVectorSpec"/>
/// (View / X / Y / Z / Picked, optional Normal, Use CPlane toggle, Refresh View, Pick..., and live XYZ readout).
/// </summary>
public sealed class VectorOptionsPanel : StackLayout
{
    private readonly bool _includeNormalOption;
    private readonly DropDown _modeDropDown;
    private readonly CheckBox _respectCPlaneCheck;
    private readonly Button _refreshViewBtn;
    private readonly Button _pickBtn;
    private readonly Button? _extraActionButton;
    private readonly Label _readoutLabel;
    private readonly Panel _cplaneRow;
    private readonly Panel _actionRow;

    private bool _suppressEvents;
    private AlignVectorSpec _spec = new();

    public AlignVectorSpec Spec => _spec;

    public IEnumerable<DropDown> TrackedDropDowns => [_modeDropDown];
    public IEnumerable<Control> TrackedSpaceConsumingControls => [_respectCPlaneCheck];
    public IEnumerable<Button> TrackedButtons => _extraActionButton is not null
        ? [_refreshViewBtn, _pickBtn, _extraActionButton]
        : [_refreshViewBtn, _pickBtn];

    public event Action<AlignVectorSpec>? SpecChanged;
    public event Action? RefreshViewRequested;
    public event Action? PickVectorRequested;

    public VectorOptionsPanel(bool includeNormalOption = false, int labelWidth = 64, Button? extraActionButton = null)
    {
        _includeNormalOption = includeNormalOption;
        _extraActionButton = extraActionButton;

        Orientation = Orientation.Vertical;
        HorizontalContentAlignment = HorizontalAlignment.Stretch;
        Spacing = 3;

        _modeDropDown = includeNormalOption
            ? ControlWindowPrimitives.CreateCompactDropDown("View", "X", "Y", "Z", "Picked", "Normal")
            : ControlWindowPrimitives.CreateCompactDropDown("View", "X", "Y", "Z", "Picked");

        _respectCPlaneCheck = ControlWindowPrimitives.CreateCheckBox(
            "Use CPlane",
            "Resolve X / Y / Z vector along the active viewport construction plane instead of World axes");

        _refreshViewBtn = ControlWindowPrimitives.CreateButton(
            "Refresh View",
            86,
            "Capture the active viewport camera direction as the projection vector");

        _pickBtn = ControlWindowPrimitives.CreateButton(
            "Pick...",
            58,
            "Pick two points in the viewport to define a custom projection vector");

        _readoutLabel = new Label
        {
            Font = ControlWindowPrimitives.DiagFont,
            TextColor = ControlWindowPrimitives.MutedTextColor,
            VerticalAlignment = VerticalAlignment.Center,
            TextAlignment = TextAlignment.Right,
            Text = "(0.00, 0.00, -1.00)"
        };

        _cplaneRow = new Panel { Content = _respectCPlaneCheck };
        var actionRowCells = new List<TableCell>(4)
        {
            new TableCell(_refreshViewBtn, false),
            new TableCell(_pickBtn, false)
        };
        if (_extraActionButton is not null)
            actionRowCells.Add(new TableCell(_extraActionButton, false));
        actionRowCells.Add(new TableCell(_readoutLabel, true));

        _actionRow = new Panel
        {
            Content = new TableLayout
            {
                Spacing = new Size(4, 0),
                Rows = { new TableRow(actionRowCells) }
            }
        };

        Items.Add(ControlWindowPrimitives.MakeLabeledRow("Vector", _modeDropDown, labelWidth));
        Items.Add(_cplaneRow);
        Items.Add(_actionRow);

        WireEvents();
        SetSpec(_spec, null);
    }

    public void SetSpec(AlignVectorSpec spec, Vector3d? resolvedDir = null)
    {
        _suppressEvents = true;
        _spec = spec;

        int maxIdx = _includeNormalOption ? 5 : 4;
        int modeIdx = System.Math.Clamp((int)spec.Mode, 0, maxIdx);
        _modeDropDown.SelectedIndex = modeIdx;
        _respectCPlaneCheck.Checked = spec.RespectCPlane;

        UpdateVisibilityAndReadout(resolvedDir);
        _suppressEvents = false;
    }

    public void SetPickEnabled(bool enabled)
    {
        _pickBtn.Enabled = enabled;
        _pickBtn.ToolTip = enabled
            ? "Pick two points in the viewport to define a custom projection vector"
            : "Pick vector is available after selecting objects";
        if (_extraActionButton is not null)
            _extraActionButton.Enabled = enabled;
    }

    public void UpdateResolvedReadout(Vector3d? resolvedDir)
    {
        if (resolvedDir is { IsValid: true } v && v.Length > 1e-6)
        {
            _readoutLabel.Text = AlignVectorHelper.FormatVector(v);
            return;
        }

        _readoutLabel.Text = _spec.Mode switch
        {
            AlignVectorMode.Normal => "(Surface Normal)",
            AlignVectorMode.Picked => "(click Pick...)",
            _ => "(unset)"
        };
    }

    private void WireEvents()
    {
        _modeDropDown.SelectedIndexChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            var mode = (AlignVectorMode)System.Math.Clamp(_modeDropDown.SelectedIndex, 0, _includeNormalOption ? 5 : 4);
            _spec = _spec with { Mode = mode };
            UpdateVisibilityAndReadout(null);
            SpecChanged?.Invoke(_spec);
        };

        _respectCPlaneCheck.CheckedChanged += (_, _) =>
        {
            if (_suppressEvents) return;
            _spec = _spec with { RespectCPlane = _respectCPlaneCheck.Checked == true };
            SpecChanged?.Invoke(_spec);
        };

        _refreshViewBtn.Click += (_, _) => RefreshViewRequested?.Invoke();
        _pickBtn.Click += (_, _) => PickVectorRequested?.Invoke();
    }

    private void UpdateVisibilityAndReadout(Vector3d? resolvedDir)
    {
        bool isAxis = _spec.Mode is AlignVectorMode.X or AlignVectorMode.Y or AlignVectorMode.Z;
        bool isView = _spec.Mode == AlignVectorMode.View;
        bool isPicked = _spec.Mode == AlignVectorMode.Picked;

        _cplaneRow.Visible = isAxis;
        _refreshViewBtn.Visible = isView;
        _pickBtn.Visible = isPicked;
        _actionRow.Visible = true;

        UpdateResolvedReadout(resolvedDir);
    }
}
