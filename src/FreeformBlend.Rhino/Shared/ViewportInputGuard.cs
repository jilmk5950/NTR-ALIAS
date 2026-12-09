using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Text;
using Eto.Forms;
using Rhino;
using Rhino.Commands;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Shared Rhino viewport keyboard-focus guard for modeless tool sessions.
/// Safely enables Rhino-style Enter/Space confirmation in the 3D viewport while ignoring
/// command-line typing (e.g., "Zebra" + Enter), IME composition, focused dialog controls,
/// open WPF dropdown popups, and docked Rhino panels, and prevents accidental command repeat.
/// </summary>
public sealed class ViewportInputGuard
{
    public const double DefaultConfirmSuppressWindowMs = 350.0;

    private const int VkBack = 0x08;
    private const int VkReturn = 0x0D;
    private const int VkEscape = 0x1B;
    private const int VkSpace = 0x20;
    private const int VkProcessKey = 0xE5; // IME composition key
    private const uint GaRoot = 2;

    private static long _lastViewportKeyboardConfirmTick;
    private bool _typingCommandInRhino;

    /// <summary>
    /// Returns true if a modeless tool session was just confirmed via viewport Enter/Space
    /// within <paramref name="windowMs"/>, consuming the flag so Rhino's command-repeat does not re-launch the command.
    /// </summary>
    public static bool WasJustConfirmedByViewportKey(double windowMs = DefaultConfirmSuppressWindowMs)
    {
        long last = _lastViewportKeyboardConfirmTick;
        if (last == 0)
            return false;

        double elapsedMs = (Stopwatch.GetTimestamp() - last) * 1000.0 / Stopwatch.Frequency;
        if (elapsedMs >= 0.0 && elapsedMs <= windowMs)
        {
            _lastViewportKeyboardConfirmTick = 0;
            return true;
        }

        return false;
    }

    /// <summary>Records the current timestamp as a viewport keyboard confirmation.</summary>
    public static void MarkViewportKeyboardConfirm()
    {
        _lastViewportKeyboardConfirmTick = Stopwatch.GetTimestamp();
    }

    /// <summary>Clears any pending Rhino command-line typing state (e.g., on Escape).</summary>
    public void ResetCommandTyping()
    {
        _typingCommandInRhino = false;
    }

    /// <summary>
    /// Evaluates a virtual-key code from <see cref="RhinoApp.KeyboardEvent"/> and returns true
    /// only when the keypress should confirm and commit the active modeless session.
    /// </summary>
    public bool ShouldHandleViewportConfirmKey(int virtualKey, bool isDialogFocused, bool isSessionBusy = false)
    {
        if (isSessionBusy || isDialogFocused || global::Rhino.Commands.Command.InCommand())
            return false;

        // Ignore Ctrl/Alt shortcuts (e.g., Ctrl+Z, Ctrl+S).
        if ((Keyboard.Modifiers & (Keys.Control | Keys.Alt)) != Keys.None)
            return false;

        if (virtualKey == VkEscape)
        {
            _typingCommandInRhino = false;
            return false;
        }

        if (virtualKey == VkSpace || virtualKey == VkReturn)
        {
            if (_typingCommandInRhino)
            {
                // User finished typing a Rhino command or IME composition (e.g., "Zebra" + Space/Enter).
                _typingCommandInRhino = false;
                return false;
            }

            if (!IsFocusInRhinoViewport())
                return false;

            MarkViewportKeyboardConfirm();
            return true;
        }

        if (!IsFocusInRhinoViewport())
            return false;

        bool isCommandChar = virtualKey == VkProcessKey
            || virtualKey == VkBack
            || (virtualKey >= 0x30 && virtualKey <= 0x39)
            || (virtualKey >= 0x41 && virtualKey <= 0x5A)
            || (virtualKey >= 0x60 && virtualKey <= 0x69)
            || virtualKey == 0xBD || virtualKey == 0xBE;
        if (isCommandChar)
            _typingCommandInRhino = true;

        return false;
    }

    /// <summary>
    /// Returns true if the given modeless Eto dialog or any of its native WPF popups/dropdowns currently holds focus.
    /// </summary>
    public static bool IsDialogInputFocused(Window? window, IEnumerable<DropDown>? dropDowns = null)
    {
        if (window is null || !window.Visible)
            return false;

        if (window.HasFocus)
            return true;

        return ControlWindowPrimitives.IsWpfWindowOrPopupActive(window, dropDowns);
    }

    /// <summary>
    /// Verifies via Win32 HWND ancestry that keyboard focus currently sits inside Rhino's viewport / main view frame
    /// rather than an edit box, docked panel, toolbar, or dropdown popup.
    /// </summary>
    public static bool IsFocusInRhinoViewport()
    {
        if (!OperatingSystem.IsWindows())
            return true;

        IntPtr focusHwnd = GetFocus();
        if (focusHwnd == IntPtr.Zero)
            return false;

        IntPtr mainHwnd = RhinoApp.MainWindowHandle();
        if (mainHwnd != IntPtr.Zero)
        {
            IntPtr rootHwnd = GetAncestor(focusHwnd, GaRoot);
            if (rootHwnd != mainHwnd)
                return false;
        }

        IntPtr cur = focusHwnd;
        int guard = 0;
        while (cur != IntPtr.Zero && cur != mainHwnd && guard++ < 16)
        {
            if (IsNonViewportControlClass(GetWindowClassName(cur)))
                return false;
            cur = GetParent(cur);
        }

        return true;
    }

    private static bool IsNonViewportControlClass(string cls)
    {
        if (string.IsNullOrEmpty(cls))
            return false;

        return cls.Equals("Edit", StringComparison.OrdinalIgnoreCase)
            || cls.StartsWith("RichEdit", StringComparison.OrdinalIgnoreCase)
            || cls.Equals("ComboBox", StringComparison.OrdinalIgnoreCase)
            || cls.Equals("ComboLBox", StringComparison.OrdinalIgnoreCase)
            || cls.Equals("ListBox", StringComparison.OrdinalIgnoreCase)
            || cls.Equals("Button", StringComparison.OrdinalIgnoreCase)
            || cls.Equals("SysTreeView32", StringComparison.OrdinalIgnoreCase)
            || cls.Equals("SysListView32", StringComparison.OrdinalIgnoreCase)
            || cls.Equals("SysTabControl32", StringComparison.OrdinalIgnoreCase)
            || cls.Equals("ToolbarWindow32", StringComparison.OrdinalIgnoreCase)
            || cls.StartsWith("msctls_", StringComparison.OrdinalIgnoreCase)
            || cls.StartsWith("HwndWrapper", StringComparison.OrdinalIgnoreCase)
            || cls.StartsWith("WindowsForms", StringComparison.OrdinalIgnoreCase)
            || cls.StartsWith("Scintilla", StringComparison.OrdinalIgnoreCase)
            || cls.StartsWith("Chrome_", StringComparison.OrdinalIgnoreCase);
    }

    private static string GetWindowClassName(IntPtr hwnd)
    {
        var sb = new StringBuilder(128);
        int len = GetClassName(hwnd, sb, sb.Capacity);
        return len > 0 ? sb.ToString(0, len) : string.Empty;
    }

    [DllImport("user32.dll")]
    private static extern IntPtr GetFocus();

    [DllImport("user32.dll")]
    private static extern IntPtr GetParent(IntPtr hWnd);

    [DllImport("user32.dll")]
    private static extern IntPtr GetAncestor(IntPtr hWnd, uint gaFlags);

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    private static extern int GetClassName(IntPtr hWnd, StringBuilder lpClassName, int nMaxCount);
}
