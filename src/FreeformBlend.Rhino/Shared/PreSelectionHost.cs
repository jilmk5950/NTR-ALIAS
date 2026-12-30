using System;
using System.ComponentModel;
using Eto.Drawing;
using Eto.Forms;
using Rhino;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Manages an Alias-style modeless floating Control Window while Rhino is in a pre-selection
/// picking phase inside <c>Command.RunCommand</c>.
/// Keeps Rhino's viewport/command line focused for picking while allowing the user to adjust
/// parameters in the floating panel, and cleanly unwinds active <c>GetObject</c>/<c>GetPoint</c>
/// calls if the panel is cancelled or closed.
/// </summary>
public sealed class PreSelectionHost : IDisposable
{
    private readonly RhinoDoc _doc;
    private Form? _dialog;
    private bool _handedOff;
    private bool _closingProgrammatically;
    private bool _dialogClosed;
    private bool _cancelledByDialog;
    private bool _pickerRestartRequested;

    public bool CancelledByDialog => _cancelledByDialog;
    public bool IsHandedOff => _handedOff;
    public Form? Dialog => _dialog;

    public PreSelectionHost(RhinoDoc doc, Form dialog)
    {
        _doc = doc ?? throw new ArgumentNullException(nameof(doc));
        _dialog = dialog ?? throw new ArgumentNullException(nameof(dialog));

        _dialog.Closing += OnDialogClosing;
        _dialog.Closed += OnDialogClosed;
        _dialog.Show();
        RhinoApp.SetFocusToMainWindow(_doc);
    }

    /// <summary>
    /// Marks this pre-selection phase as cancelled by the dialog (Cancel button or window close)
    /// and posts a Rhino cancel event to exit any active viewport picker immediately.
    /// </summary>
    public void RequestCancel()
    {
        if (_handedOff)
            return;

        _pickerRestartRequested = false;
        _cancelledByDialog = true;
        RhinoApp.PostCancelEvent(_doc.RuntimeSerialNumber);
    }

    /// <summary>
    /// Requests the active pre-selection picker loop to restart (e.g., when switching between
    /// Edge and Project picking modes in the floating dialog) without cancelling the command.
    /// </summary>
    public void RequestPickerRestart()
    {
        if (_handedOff || _cancelledByDialog)
            return;

        _pickerRestartRequested = true;
        RhinoApp.PostCancelEvent(_doc.RuntimeSerialNumber);
    }

    /// <summary>
    /// Consumes and clears a pending picker restart request. Returns false if the dialog was
    /// cancelled or closed so genuine cancellation always takes precedence.
    /// </summary>
    public bool ConsumePickerRestart()
    {
        if (_cancelledByDialog || !_pickerRestartRequested)
            return false;

        _pickerRestartRequested = false;
        return true;
    }

    /// <summary>
    /// Seamlessly replaces the hosted floating dialog (e.g., when FreeformAlign picks a curve and
    /// transitions to Curve Align), optionally preserving the exact screen position.
    /// </summary>
    public void SwapDialog(Form newDialog, bool preserveLocation = true)
    {
        ArgumentNullException.ThrowIfNull(newDialog);

        Point? prevLoc = (_dialog is not null && !_dialogClosed) ? _dialog.Location : null;
        var oldDialog = _dialog;
        if (oldDialog is not null)
        {
            oldDialog.Closing -= OnDialogClosing;
            oldDialog.Closed -= OnDialogClosed;
            if (!_dialogClosed)
            {
                _closingProgrammatically = true;
                try
                {
                    oldDialog.Close();
                }
                catch
                {
                    // Ignore teardown errors from already-closing native windows.
                }
                finally
                {
                    _closingProgrammatically = false;
                }
            }
        }

        _dialogClosed = false;
        _dialog = newDialog;
        _dialog.Closing += OnDialogClosing;
        _dialog.Closed += OnDialogClosed;
        _dialog.Show();
        if (preserveLocation && prevLoc.HasValue)
            _dialog.Location = prevLoc.Value;

        RhinoApp.SetFocusToMainWindow(_doc);
    }

    /// <summary>
    /// Transfers ownership of the currently open dialog to a live interactive session so
    /// <see cref="Dispose"/> will not close it.
    /// </summary>
    public void MarkHandedOff()
    {
        _handedOff = true;
        if (_dialog is not null)
        {
            _dialog.Closing -= OnDialogClosing;
            _dialog.Closed -= OnDialogClosed;
        }
    }

    private void OnDialogClosing(object? sender, CancelEventArgs e)
    {
        if (_handedOff || _closingProgrammatically)
            return;

        _pickerRestartRequested = false;
        _cancelledByDialog = true;
        RhinoApp.PostCancelEvent(_doc.RuntimeSerialNumber);
    }

    private void OnDialogClosed(object? sender, EventArgs e)
    {
        _dialogClosed = true;
    }

    public void Dispose()
    {
        var dialog = _dialog;
        if (dialog is null)
            return;

        dialog.Closing -= OnDialogClosing;
        dialog.Closed -= OnDialogClosed;

        if (!_handedOff && !_dialogClosed)
        {
            _closingProgrammatically = true;
            try
            {
                dialog.Close();
            }
            catch
            {
                // Ignore teardown errors from already-closing native windows.
            }
            finally
            {
                _closingProgrammatically = false;
            }
        }

        _dialog = null;
    }
}
