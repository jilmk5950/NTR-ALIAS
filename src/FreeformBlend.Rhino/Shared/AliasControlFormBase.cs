using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;
using Rhino.UI;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Base class for Alias-style modeless floating Control Windows in Rhino 9.
/// Provides standard non-blocking window flags, automatic multi-monitor DPI screen clamping,
/// persistent screen-position storage via <see cref="FreeformBlendPlugin.Settings"/>,
/// WPF focus/dropdown popup detection, and safe Rhino keyboard shortcut routing.
/// </summary>
public abstract class AliasControlFormBase : Form
{
    private bool _windowFocused;
    private bool _hasShown;
    private string _locationSettingsPrefix = string.Empty;
    private Point? _initialTargetLocation;
    private Point? _lastValidLocation;

    /// <summary>
    /// DropDown controls hosted in this form, used to detect open WPF dropdown popups
    /// so Enter/Space/Escape never leak to Rhino's viewport keyboard hook.
    /// </summary>
    protected virtual IEnumerable<DropDown> TrackedDropDowns => Array.Empty<DropDown>();

    /// <summary>NumericStepper controls hosted in this form (protects typing from Enter/Space/Ctrl+Z).</summary>
    protected virtual IEnumerable<NumericStepper> TrackedNumericSteppers => Array.Empty<NumericStepper>();

    /// <summary>CheckBox / space-consuming controls hosted in this form.</summary>
    protected virtual IEnumerable<Control> TrackedSpaceConsumingControls => Array.Empty<Control>();

    /// <summary>Buttons hosted in this form (protects Enter/Space activation on focused buttons).</summary>
    protected virtual IEnumerable<Button> TrackedButtons => Array.Empty<Button>();

    /// <summary>
    /// Dynamically checks both Eto focus state and native WPF window/popup activity (including open DropDown popups).
    /// </summary>
    public bool IsWindowFocused =>
        _windowFocused || ControlWindowPrimitives.IsWpfWindowOrPopupActive(this, TrackedDropDowns);

    protected AliasControlFormBase()
    {
        Owner = RhinoEtoApp.MainWindow;
        Topmost = false;
        Resizable = false;
        Minimizable = false;
        Maximizable = false;
        ShowInTaskbar = false;
        Padding = new Padding(6, 5, 6, 6);

        GotFocus += (_, _) => _windowFocused = true;
        LostFocus += (_, _) => _windowFocused = false;

        Shown += (_, _) =>
        {
            if (_initialTargetLocation.HasValue && Location != _initialTargetLocation.Value)
                Location = _initialTargetLocation.Value;
            _hasShown = true;
            if (Location.X > -10000 && Location.Y > -10000)
                _lastValidLocation = Location;
        };

        LocationChanged += (_, _) =>
        {
            if (!_hasShown)
                return;
            if (Location.X > -10000 && Location.Y > -10000)
                _lastValidLocation = Location;
        };

        Closing += (_, _) => SaveCurrentWindowLocation();
        Closed += (_, _) => _windowFocused = false;
    }

    /// <summary>
    /// Sizes and places the modeless control window adaptively within active monitor working areas,
    /// restoring the last saved screen coordinates for <paramref name="settingsKeyPrefix"/> when visible.
    /// </summary>
    protected void ApplyAdaptiveSizeAndLocation(string settingsKeyPrefix, int baseWidth, int baseHeight)
    {
        _locationSettingsPrefix = settingsKeyPrefix ?? string.Empty;

        try
        {
            var screens = Screen.Screens;
            var ownerScreen = Owner?.Screen ?? Screen.PrimaryScreen;
            var targetScreen = ownerScreen;

            bool hasSaved = TryLoadWindowLocation(_locationSettingsPrefix, out int savedX, out int savedY);
            if (hasSaved && screens is not null)
            {
                var probe = new PointF(savedX + baseWidth * 0.5f, savedY + 24f);
                foreach (var sc in screens)
                {
                    if (sc.WorkingArea.Contains(probe))
                    {
                        targetScreen = sc;
                        break;
                    }
                }
            }

            var workArea = targetScreen?.WorkingArea ?? new RectangleF(0, 0, 1920, 1040);

            int maxW = System.Math.Max(System.Math.Min(304, baseWidth), (int)System.Math.Floor(workArea.Width * 0.45));
            int maxH = System.Math.Max(360, (int)System.Math.Floor(workArea.Height * 0.85));
            int targetW = System.Math.Min(baseWidth, maxW);
            int targetH = System.Math.Min(baseHeight, maxH);

            ClientSize = new Size(targetW, targetH);
            MinimumSize = ClientSize;

            int approxOuterW = targetW + 16;
            int approxOuterH = targetH + 38;

            int locX;
            int locY;
            if (hasSaved)
            {
                bool onAnyScreen = false;
                if (screens is not null)
                {
                    float sRight = savedX + approxOuterW;
                    float sBottom = savedY + approxOuterH;
                    foreach (var sc in screens)
                    {
                        var wa = sc.WorkingArea;
                        float overlapW = System.Math.Min(wa.Right, sRight) - System.Math.Max(wa.Left, savedX);
                        float overlapH = System.Math.Min(wa.Bottom, sBottom) - System.Math.Max(wa.Top, savedY);
                        if (overlapW >= 100f && overlapH >= 60f)
                        {
                            targetScreen = sc;
                            workArea = wa;
                            onAnyScreen = true;
                            break;
                        }
                    }
                }

                if (onAnyScreen)
                {
                    locX = ClampInt(savedX, (int)workArea.Left, (int)(workArea.Right - approxOuterW));
                    locY = ClampInt(savedY, (int)workArea.Top, (int)(workArea.Bottom - approxOuterH));
                }
                else
                {
                    (locX, locY) = ComputeDefaultLocation(workArea, approxOuterW, approxOuterH);
                }
            }
            else
            {
                (locX, locY) = ComputeDefaultLocation(workArea, approxOuterW, approxOuterH);
            }

            var targetLoc = new Point(locX, locY);
            _initialTargetLocation = targetLoc;
            Location = targetLoc;
            _lastValidLocation = targetLoc;
        }
        catch
        {
            ClientSize = new Size(baseWidth, baseHeight);
        }
    }

    /// <summary>
    /// Attaches standard Rhino modeless dialog shortcuts (Ctrl+Z Undo, Ctrl+Y Redo, Esc Cancel, Enter/Space Confirm)
    /// while respecting focused text/stepper inputs, checkboxes, buttons, and open dropdown menus.
    /// </summary>
    protected void AttachStandardShortcuts(
        Action? onUndo,
        Action? onRedo,
        Action? onCancel,
        Action? onConfirm,
        Action? beforeInvoke = null)
    {
        KeyDown += (_, e) =>
        {
            bool anyDropOpen = ControlWindowPrimitives.IsAnyDropDownOpen(TrackedDropDowns);
            if (e.Control && e.Key == Keys.Z && !IsAnyStepperFocused() && !anyDropOpen)
            {
                e.Handled = true;
                beforeInvoke?.Invoke();
                onUndo?.Invoke();
            }
            else if (e.Control && e.Key == Keys.Y && !IsAnyStepperFocused() && !anyDropOpen)
            {
                e.Handled = true;
                beforeInvoke?.Invoke();
                onRedo?.Invoke();
            }
            else if (e.Key == Keys.Escape)
            {
                if (anyDropOpen)
                    return;
                e.Handled = true;
                beforeInvoke?.Invoke();
                onCancel?.Invoke();
            }
            else if (e.Key == Keys.Enter &&
                     !IsAnyStepperFocused() &&
                     !IsAnyButtonFocused() &&
                     !ControlWindowPrimitives.IsAnyDropDownFocused(TrackedDropDowns) &&
                     !anyDropOpen)
            {
                e.Handled = true;
                beforeInvoke?.Invoke();
                onConfirm?.Invoke();
            }
            else if (e.Key == Keys.Space &&
                     !IsAnyStepperFocused() &&
                     !IsAnySpaceConsumingFocused() &&
                     !IsAnyButtonFocused() &&
                     !ControlWindowPrimitives.IsAnyDropDownFocused(TrackedDropDowns) &&
                     !anyDropOpen)
            {
                e.Handled = true;
                beforeInvoke?.Invoke();
                onConfirm?.Invoke();
            }
        };
    }

    private bool IsAnyStepperFocused()
    {
        foreach (var s in TrackedNumericSteppers)
        {
            if (s.HasFocus)
                return true;
        }
        return false;
    }

    private bool IsAnyButtonFocused()
    {
        foreach (var b in TrackedButtons)
        {
            if (b.HasFocus)
                return true;
        }
        return false;
    }

    private bool IsAnySpaceConsumingFocused()
    {
        foreach (var c in TrackedSpaceConsumingControls)
        {
            if (c.HasFocus)
                return true;
        }
        return false;
    }

    private void SaveCurrentWindowLocation()
    {
        var loc = (Location.X > -10000 && Location.Y > -10000) ? Location : _lastValidLocation;
        if (!loc.HasValue || string.IsNullOrEmpty(_locationSettingsPrefix))
            return;

        var settings = FreeformBlendPlugin.Instance?.Settings;
        if (settings is null)
            return;

        settings.SetBool($"UI.{_locationSettingsPrefix}HasDialogLocation", true);
        settings.SetInteger($"UI.{_locationSettingsPrefix}DialogLocationX", loc.Value.X);
        settings.SetInteger($"UI.{_locationSettingsPrefix}DialogLocationY", loc.Value.Y);
    }

    private static bool TryLoadWindowLocation(string prefix, out int x, out int y)
    {
        x = 0;
        y = 0;
        if (string.IsNullOrEmpty(prefix))
            return false;

        var settings = FreeformBlendPlugin.Instance?.Settings;
        if (settings is null || !settings.GetBool($"UI.{prefix}HasDialogLocation", false))
            return false;

        x = settings.GetInteger($"UI.{prefix}DialogLocationX", 0);
        y = settings.GetInteger($"UI.{prefix}DialogLocationY", 0);
        return true;
    }

    private static (int X, int Y) ComputeDefaultLocation(RectangleF workArea, int outerW, int outerH)
    {
        int x = (int)workArea.Left + 44;
        int y = (int)workArea.Top + 120;
        x = ClampInt(x, (int)workArea.Left, (int)(workArea.Right - outerW));
        y = ClampInt(y, (int)workArea.Top, (int)(workArea.Bottom - outerH));
        return (x, y);
    }

    private static int ClampInt(int value, int min, int max)
    {
        if (max < min)
            return min;
        return System.Math.Clamp(value, min, max);
    }
}
