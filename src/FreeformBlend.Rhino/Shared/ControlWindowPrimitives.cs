using System;
using System.Collections.Generic;
using Eto.Drawing;
using Eto.Forms;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Compact 8pt Eto.Forms styling constants, control factories, row layout builders,
/// WPF reflection interop helpers, and slider settle guard shared across Alias-style
/// modeless Control Windows in Rhino 9.
/// </summary>
public static class ControlWindowPrimitives
{
    public const int CompactControlHeight = 21;
    public const int CompactButtonHeight = 22;
    public const double CompactWpfFontSizeDip = 10.67; // 8pt in WPF DIP (8 * 96 / 72)

    public static readonly Font UiFont = SystemFonts.Default(8f);
    public static readonly Font BoldFont = SystemFonts.Bold(8f);
    public static readonly Font SectionFont = SystemFonts.Bold(7.5f);
    public static readonly Font DiagFont = SystemFonts.Default(7.5f);

    public static Color DividerColor => new(SystemColors.ControlText, 0.18f);
    public static Color MutedTextColor => new(SystemColors.ControlText, 0.58f);
    public static Color SectionHeaderColor => new(SystemColors.ControlText, 0.74f);
    public static readonly Color PreSelectionStatusColor = Color.FromArgb(40, 145, 225);
    public const string PreSelectionHintText = "Adjust parameters above, then select in viewport (Esc to cancel).";

    // --- Compact control factories ---

    public static CheckBox CreateCheckBox(string text, string? toolTip = null) => new()
    {
        Text = text,
        Font = UiFont,
        ToolTip = toolTip ?? string.Empty
    };

    public static NumericStepper CreateStepper(
        double min,
        double max,
        double increment,
        int decimals,
        int width,
        string? toolTip = null) => new()
    {
        MinValue = min,
        MaxValue = max,
        Increment = increment,
        DecimalPlaces = decimals,
        Width = width,
        Height = CompactControlHeight,
        Font = UiFont,
        ToolTip = toolTip ?? string.Empty
    };

    public static Button CreateButton(string text, int width = -1, string? toolTip = null)
    {
        var btn = new Button
        {
            Text = text,
            Font = UiFont,
            Height = CompactButtonHeight,
            ToolTip = toolTip ?? string.Empty
        };
        if (width > 0)
            btn.Width = width;
        return btn;
    }

    public static Slider CreateSmoothSlider(int min, int max, int tickFreq)
    {
        var s = new Slider
        {
            MinValue = min,
            MaxValue = max,
            TickFrequency = tickFreq,
            SnapToTick = false,
            Height = CompactControlHeight
        };

        // On Windows Rhino 9 (Eto.Wpf), enable track click-to-jump and hide dense tick marks for smooth dragging.
        try
        {
            var native = s.ControlObject;
            if (native is not null)
            {
                var type = native.GetType();
                type.GetProperty("IsMoveToPointEnabled")?.SetValue(native, true);
                var tpProp = type.GetProperty("TickPlacement");
                if (tpProp is not null && tpProp.PropertyType.IsEnum)
                    tpProp.SetValue(native, Enum.ToObject(tpProp.PropertyType, 0)); // TickPlacement.None
            }
        }
        catch
        {
            // Ignore on non-WPF platforms.
        }

        return s;
    }

    public static DropDown CreateCompactDropDown(params string[] items)
    {
        var dd = new DropDown
        {
            Font = UiFont,
            Height = CompactControlHeight
        };
        foreach (string item in items)
            dd.Items.Add(item);
        return dd;
    }

    public static DropDown CreateContinuityDropDown() =>
        CreateCompactDropDown("G0 Position", "G1 Tangent", "G2 Curvature", "G3 Curvature");

    // --- Layout primitives ---

    public static Panel CreateDivider() => new()
    {
        Height = 1,
        BackgroundColor = DividerColor
    };

    public static Label MakeLeftLabel(string text, int width) => new()
    {
        Text = text,
        Font = UiFont,
        Width = width,
        Wrap = WrapMode.None,
        TextAlignment = TextAlignment.Left,
        VerticalAlignment = VerticalAlignment.Center
    };

    public static Label MakeBoldLabel(string text, int width) => new()
    {
        Text = text,
        Font = BoldFont,
        Width = width,
        Wrap = WrapMode.None,
        TextAlignment = TextAlignment.Left,
        VerticalAlignment = VerticalAlignment.Center
    };

    public static Label MakeCenteredMutedLabel(string text, int width) => new()
    {
        Text = text,
        Font = UiFont,
        Width = width,
        Wrap = WrapMode.None,
        TextColor = MutedTextColor,
        TextAlignment = TextAlignment.Center,
        VerticalAlignment = VerticalAlignment.Center
    };

    public static Control MakeSectionHeader(string title) => new TableLayout
    {
        Spacing = new Size(5, 0),
        Padding = new Padding(0, 2, 0, 1),
        Rows =
        {
            new TableRow(
                new TableCell(new Label
                {
                    Text = title,
                    Font = SectionFont,
                    TextColor = SectionHeaderColor,
                    VerticalAlignment = VerticalAlignment.Center
                }, false),
                new TableCell(new StackLayout
                {
                    Orientation = Orientation.Vertical,
                    HorizontalContentAlignment = HorizontalAlignment.Stretch,
                    Padding = new Padding(0, 6, 0, 0),
                    Items = { CreateDivider() }
                }, true))
        }
    };

    public static Control MakeLabeledRow(string labelText, Control control, int labelWidth, bool stretchControl = true) => new TableLayout
    {
        Spacing = new Size(4, 0),
        Rows =
        {
            stretchControl
                ? new TableRow(new TableCell(MakeLeftLabel(labelText, labelWidth), false), new TableCell(control, true))
                : new TableRow(new TableCell(MakeLeftLabel(labelText, labelWidth), false), new TableCell(control, false), new TableCell(null, true))
        }
    };

    public static Control MakeSliderRow(string labelText, Slider slider, NumericStepper stepper, int labelWidth) => new TableLayout
    {
        Spacing = new Size(4, 0),
        Rows =
        {
            new TableRow(
                new TableCell(MakeLeftLabel(labelText, labelWidth), false),
                new TableCell(slider, true),
                new TableCell(stepper, false))
        }
    };

    public static Control MakeCheckPairRow(CheckBox left, CheckBox right) => new TableLayout
    {
        Spacing = new Size(6, 0),
        Rows =
        {
            new TableRow(
                new TableCell(left, true),
                new TableCell(right, true))
        }
    };

    public static Control MakeThreeControlRow(string labelText, Control c1, Control c2, Control c3, int labelWidth) => new TableLayout
    {
        Spacing = new Size(3, 0),
        Rows =
        {
            new TableRow(
                new TableCell(MakeLeftLabel(labelText, labelWidth), false),
                new TableCell(c1, true),
                new TableCell(c2, true),
                new TableCell(c3, true))
        }
    };

    public static Scrollable CreateVerticalScrollable(Control content)
    {
        var scroll = new Scrollable
        {
            Content = content,
            Border = BorderType.None,
            ExpandContentWidth = true
        };
        DisableHorizontalScrollBar(scroll);
        return scroll;
    }

    // --- WPF reflection interop helpers (safe no-op on non-WPF platforms) ---

    public static void ApplyCompactWpfFont(Control control, double fontSizeDip = CompactWpfFontSizeDip)
    {
        try
        {
            var native = control.ControlObject;
            native?.GetType().GetProperty("FontSize")?.SetValue(native, fontSizeDip);
        }
        catch
        {
            // Ignore on non-WPF platforms.
        }
    }

    public static void DisableHorizontalScrollBar(Scrollable scrollable)
    {
        static void ApplyToObject(object? obj, int depth)
        {
            if (obj is null || depth > 4)
                return;

            var type = obj.GetType();
            var hProp = type.GetProperty("HorizontalScrollBarVisibility");
            if (hProp is not null && hProp.PropertyType.IsEnum)
                hProp.SetValue(obj, Enum.ToObject(hProp.PropertyType, 0)); // ScrollBarVisibility.Disabled

            var vProp = type.GetProperty("VerticalScrollBarVisibility");
            if (vProp is not null && vProp.PropertyType.IsEnum)
                vProp.SetValue(obj, Enum.ToObject(vProp.PropertyType, 1)); // ScrollBarVisibility.Auto

            var childProp = type.GetProperty("Child") ?? type.GetProperty("Content");
            if (childProp is not null && childProp.GetIndexParameters().Length == 0)
            {
                var nested = childProp.GetValue(obj);
                if (nested is not null && !ReferenceEquals(nested, obj))
                    ApplyToObject(nested, depth + 1);
            }
        }

        try
        {
            ApplyToObject(scrollable.ControlObject, 0);
            scrollable.LoadComplete += (_, _) =>
            {
                try { ApplyToObject(scrollable.ControlObject, 0); }
                catch { /* Ignore on non-WPF platforms. */ }
            };
        }
        catch
        {
            // Ignore on non-WPF platforms.
        }
    }

    public static bool GetWpfBoolProperty(object? nativeControl, string propertyName)
    {
        if (nativeControl is null)
            return false;

        try
        {
            var prop = nativeControl.GetType().GetProperty(propertyName);
            if (prop is not null && prop.PropertyType == typeof(bool))
                return prop.GetValue(nativeControl) is true;
        }
        catch
        {
            // Ignore on non-WPF platforms or when native handle is torn down.
        }

        return false;
    }

    public static bool IsAnyDropDownOpen(IEnumerable<DropDown>? dropDowns)
    {
        if (dropDowns is null)
            return false;

        foreach (var dd in dropDowns)
        {
            if (GetWpfBoolProperty(dd.ControlObject, "IsDropDownOpen"))
                return true;
        }

        return false;
    }

    public static bool IsAnyDropDownFocused(IEnumerable<DropDown>? dropDowns)
    {
        if (dropDowns is null)
            return false;

        foreach (var dd in dropDowns)
        {
            if (dd.HasFocus ||
                GetWpfBoolProperty(dd.ControlObject, "IsKeyboardFocusWithin") ||
                GetWpfBoolProperty(dd.ControlObject, "IsDropDownOpen"))
            {
                return true;
            }
        }

        return false;
    }

    public static bool IsWpfWindowOrPopupActive(Window window, IEnumerable<DropDown>? dropDowns = null)
    {
        if (!window.Visible)
            return false;

        object? nativeWindow = window.ControlObject;
        if (GetWpfBoolProperty(nativeWindow, "IsActive") ||
            GetWpfBoolProperty(nativeWindow, "IsKeyboardFocusWithin"))
        {
            return true;
        }

        return IsAnyDropDownOpen(dropDowns);
    }

    /// <summary>
    /// Creates a 40ms UITimer-backed slider release detector because WPF's internal Slider Thumb
    /// can swallow Eto MouseUp events during fast drags. Call <see cref="SliderSettleGuard.NotifyDragTick"/>
    /// on slider ValueChanged and <see cref="SliderSettleGuard.CompleteNow"/> on MouseUp.
    /// </summary>
    public static SliderSettleGuard AttachSliderSettleTimer(Action onDragCompleted, double intervalSeconds = 0.04) =>
        new(onDragCompleted, intervalSeconds);
}

/// <summary>
/// Reliable slider drag-release detector polling <see cref="Mouse.Buttons"/> at 40ms intervals.
/// </summary>
public sealed class SliderSettleGuard : IDisposable
{
    private readonly UITimer _timer;
    private readonly Action _onDragCompleted;
    private bool _dragActive;
    private bool _disposed;

    public SliderSettleGuard(Action onDragCompleted, double intervalSeconds = 0.04)
    {
        _onDragCompleted = onDragCompleted ?? throw new ArgumentNullException(nameof(onDragCompleted));
        _timer = new UITimer { Interval = intervalSeconds };
        _timer.Elapsed += OnElapsed;
    }

    public bool IsDragActive => _dragActive;

    public void NotifyDragTick()
    {
        if (_disposed)
            return;

        _dragActive = true;
        if (!_timer.Started)
            _timer.Start();
    }

    public void CompleteNow()
    {
        if (!_dragActive)
            return;

        _dragActive = false;
        _timer.Stop();
        _onDragCompleted();
    }

    public void Stop()
    {
        _dragActive = false;
        _timer.Stop();
    }

    private void OnElapsed(object? sender, EventArgs e)
    {
        if (!_dragActive)
        {
            _timer.Stop();
            return;
        }

        if ((Mouse.Buttons & MouseButtons.Primary) == 0)
            CompleteNow();
    }

    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;
        _dragActive = false;
        _timer.Elapsed -= OnElapsed;
        _timer.Stop();
        _timer.Dispose();
    }
}
