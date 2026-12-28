using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Text;
using Eto.Forms;
using FreeformBlend.Core.Models;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a non-blocking live interactive Freeform Curve Blend creation or Query Edit session:
/// maintains a live NurbsCurve in the document (so native CurvatureGraph and GCon work live),
/// owns the overlay DisplayConduit, MouseCallback, and modeless Eto.Forms control window,
/// reacts live to parent object edits, and commits with a single clean Undo record.
/// </summary>
public sealed class CurveBlendSession : IInteractiveToolSession, IDisposable
{
    private static CurveBlendSession? _activeSession;
    private static long _lastViewportKeyboardConfirmTick;

    private const long DragThrottleMs = 20;
    private const int MaxSessionHistory = 64;

    private readonly record struct SessionSnapshot(
        CurveAnchorRef Side1Anchor,
        CurveAnchorRef Side2Anchor,
        CurveBlendParameters Parameters,
        bool CreateHistory);

    private readonly RhinoDoc _doc;
    private readonly Guid _existingCurveId;
    private readonly CurveBlendDisplayConduit _conduit;
    private readonly CurveBlendMouseCallback _mouseCallback;
    private readonly FreeformCurveBlendDialog _dialog;
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();
    private readonly List<SessionSnapshot> _history = new();
    private int _historyIndex = -1;

    private CurveBlendDefinition _definition;
    private RhinoCurveBlendOutput? _currentOutput;
    private Guid _livePreviewId;
    private bool _isMutatingLiveObject;
    private bool _isCommitting;
    private bool _pendingDeleteCheck;
    private bool _pendingDragRecompute;
    private bool _typingCommandInRhino;
    private bool _closed;

    public static Guid ActiveEditedCurveId => _activeSession is { _closed: false, _isCommitting: false } s
        ? s._existingCurveId
        : Guid.Empty;

    internal static bool IsMutatingLiveObject => _activeSession is { _closed: false, _isMutatingLiveObject: true };

    internal static bool WasJustConfirmedByViewportKey()
    {
        long last = _lastViewportKeyboardConfirmTick;
        if (last == 0) return false;
        double elapsedMs = (Stopwatch.GetTimestamp() - last) * 1000.0 / Stopwatch.Frequency;
        if (elapsedMs >= 0.0 && elapsedMs <= 350.0)
        {
            _lastViewportKeyboardConfirmTick = 0;
            return true;
        }
        return false;
    }

    private CurveBlendSession(RhinoDoc doc, CurveBlendDefinition initialDefinition, Guid existingCurveId, FreeformCurveBlendDialog? existingDialog = null)
    {
        _doc = doc;
        _existingCurveId = existingCurveId;
        _definition = initialDefinition.Clone();

        _conduit = new CurveBlendDisplayConduit
        {
            Definition = _definition,
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance
        };

        _mouseCallback = new CurveBlendMouseCallback(
            _doc,
            _conduit,
            () => _definition.Clone(),
            GetExcludedOsnapObjectIds,
            OnViewportHandleEdited,
            OnDragCompleted,
            CommitAndClose,
            () => _doc.Views.Redraw());

        if (existingDialog is not null)
        {
            _dialog = existingDialog;
            _dialog.SetPreSelectionMode(false);
            _dialog.UpdateAnchorCapabilities(_definition.Side1Anchor.HasSurface, _definition.Side2Anchor.HasSurface, _definition.SupportsRebuild);
            _dialog.SyncFromDefinition(_definition);
        }
        else
        {
            _dialog = new FreeformCurveBlendDialog(_definition, isEditMode: existingCurveId != Guid.Empty);
        }
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnDragCompleted;
        _dialog.UndoRequested += OnSessionUndoRequested;
        _dialog.RedoRequested += OnSessionRedoRequested;
        _dialog.ResetDefaultsRequested += OnResetDefaultsRequested;
        _dialog.ApplyRequested += CommitAndClose;
        _dialog.CancelRequested += CancelAndClose;
        _dialog.Closed += (_, _) => Cleanup();
    }

    public static void CloseActiveSession() => _activeSession?.CancelAndClose();

    uint IInteractiveToolSession.DocumentRuntimeSerialNumber => _doc.RuntimeSerialNumber;
    bool IInteractiveToolSession.IsMutatingLiveObject => !_closed && _isMutatingLiveObject;
    Guid IInteractiveToolSession.ActiveEditedObjectId => !_closed && !_isCommitting ? _existingCurveId : Guid.Empty;
    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();
    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds) =>
        NotifyParentsChanged(docSerial, changedIds);

    public static void Start(RhinoDoc doc, CurveBlendDefinition initialDefinition, Guid existingCurveId = default, FreeformCurveBlendDialog? existingDialog = null)
    {
        ActiveSessionManager.CancelActiveSession();
        _activeSession?.CancelAndClose();

        var session = new CurveBlendSession(doc, initialDefinition, existingCurveId, existingDialog);
        _activeSession = session;
        ActiveSessionManager.RegisterActive(session);
        session.Begin();
    }

    internal static void NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        var s = _activeSession;
        if (s is null || s._closed || s._doc.RuntimeSerialNumber != docSerial)
            return;

        if (s._definition.ReferencesAny(changedIds))
            s.Recompute();
    }

    private void Begin()
    {
        BlendHistoryManager.Start();

        // In Query Edit mode, hide the original committed curve via ObjectCulling so its Rhino
        // RuntimeSerialNumber and Undo chain remain 100% intact until CommitAndClose().
        _conduit.HiddenOriginalCurveId = _existingCurveId;

        _conduit.Enabled = true;
        _mouseCallback.Enabled = true;
        RhinoDoc.CloseDocument += OnDocumentClosed;
        RhinoDoc.DeleteRhinoObject += OnDeleteRhinoObject;
        RhinoApp.KeyboardEvent += OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed += OnRhinoEscapeKeyPressed;

        PushHistorySnapshot(_definition);
        Recompute();
        if (!_dialog.Visible)
            _dialog.Show();
    }

    private void OnRhinoEscapeKeyPressed(object? sender, EventArgs e)
    {
        if (_closed || _isCommitting || global::Rhino.Commands.Command.InCommand())
            return;

        _typingCommandInRhino = false;
        Application.Instance.AsyncInvoke(CancelAndClose);
    }

    private void OnRhinoKeyboardEvent(int key)
    {
        if (_closed || _isCommitting || _dialog.IsWindowFocused || global::Rhino.Commands.Command.InCommand())
            return;

        // Ignore Ctrl/Alt shortcuts in Rhino's viewport so native Ctrl+Z/Ctrl+S are never double-triggered.
        if ((Keyboard.Modifiers & (Keys.Control | Keys.Alt)) != Keys.None)
            return;

        const int VkBack = 0x08;
        const int VkReturn = 0x0D;
        const int VkEscape = 0x1B;
        const int VkSpace = 0x20;
        const int VkProcessKey = 0xE5; // IME composition key

        if (key == VkEscape)
        {
            _typingCommandInRhino = false;
            return;
        }

        if (key == VkSpace || key == VkReturn)
        {
            if (_typingCommandInRhino)
            {
                _typingCommandInRhino = false;
                return;
            }

            if (!IsFocusInRhinoViewport())
                return;

            _lastViewportKeyboardConfirmTick = Stopwatch.GetTimestamp();
            Application.Instance.AsyncInvoke(CommitAndClose);
            return;
        }

        if (!IsFocusInRhinoViewport())
            return;

        bool isCommandChar = key == VkProcessKey
            || key == VkBack
            || (key >= 0x30 && key <= 0x39)
            || (key >= 0x41 && key <= 0x5A)
            || (key >= 0x60 && key <= 0x69)
            || key == 0xBD || key == 0xBE;
        if (isCommandChar)
            _typingCommandInRhino = true;
    }

    private static bool IsFocusInRhinoViewport()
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

    private const uint GaRoot = 2;

    [DllImport("user32.dll")]
    private static extern IntPtr GetFocus();

    [DllImport("user32.dll")]
    private static extern IntPtr GetParent(IntPtr hWnd);

    [DllImport("user32.dll")]
    private static extern IntPtr GetAncestor(IntPtr hWnd, uint gaFlags);

    [DllImport("user32.dll", CharSet = CharSet.Unicode)]
    private static extern int GetClassName(IntPtr hWnd, StringBuilder lpClassName, int nMaxCount);

    private void OnResetDefaultsRequested()
    {
        if (_closed || _isCommitting)
            return;

        FreeformBlendPlugin.Instance?.ResetCurveUserPreferences();

        _definition = new CurveBlendDefinition
        {
            OwnerObjectId = _definition.OwnerObjectId,
            Side1Anchor = _definition.Side1Anchor with { FlipTangent = false },
            Side2Anchor = _definition.Side2Anchor with { FlipTangent = false },
            Parameters = new CurveBlendParameters(),
            CreateMetadata = true,
            CreateHistory = true,
            ShowControlPolygon = true
        };

        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition);
        PushHistorySnapshot(_definition);
        Recompute();
    }

    private IReadOnlyCollection<Guid> GetExcludedOsnapObjectIds()
    {
        if (_livePreviewId != Guid.Empty && _existingCurveId != Guid.Empty)
            return [_livePreviewId, _existingCurveId];
        if (_livePreviewId != Guid.Empty)
            return [_livePreviewId];
        if (_existingCurveId != Guid.Empty)
            return [_existingCurveId];
        return Array.Empty<Guid>();
    }

    private static SessionSnapshot CreateSnapshot(CurveBlendDefinition def) => new(
        def.Side1Anchor,
        def.Side2Anchor,
        def.Parameters with { },
        def.CreateHistory);

    private void PushHistorySnapshot(CurveBlendDefinition def)
    {
        var snapshot = CreateSnapshot(def);
        if (_historyIndex >= 0 && _historyIndex < _history.Count && _history[_historyIndex].Equals(snapshot))
        {
            UpdateUndoRedoButtons();
            return;
        }

        if (_historyIndex + 1 < _history.Count)
            _history.RemoveRange(_historyIndex + 1, _history.Count - (_historyIndex + 1));

        _history.Add(snapshot);
        if (_history.Count > MaxSessionHistory)
            _history.RemoveAt(0);

        _historyIndex = _history.Count - 1;
        UpdateUndoRedoButtons();
    }

    private void OnSessionUndoRequested()
    {
        if (_closed || _isCommitting || _historyIndex <= 0)
            return;

        _historyIndex--;
        ApplyHistoryEntry(_history[_historyIndex]);
    }

    private void OnSessionRedoRequested()
    {
        if (_closed || _isCommitting || _historyIndex < 0 || _historyIndex >= _history.Count - 1)
            return;

        _historyIndex++;
        ApplyHistoryEntry(_history[_historyIndex]);
    }

    private void ApplyHistoryEntry(SessionSnapshot target)
    {
        _pendingDragRecompute = false;
        _definition.Side1Anchor = target.Side1Anchor;
        _definition.Side2Anchor = target.Side2Anchor;
        _definition.Parameters = target.Parameters with { };
        _definition.CreateMetadata = true;
        _definition.CreateHistory = target.CreateHistory;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition);
        UpdateUndoRedoButtons();
        Recompute();
    }

    private void UpdateUndoRedoButtons()
    {
        bool canUndo = _historyIndex > 0;
        bool canRedo = _historyIndex >= 0 && _historyIndex < _history.Count - 1;
        _dialog.UpdateUndoRedoState(canUndo, canRedo);
    }

    private void OnDocumentClosed(object? sender, DocumentEventArgs e)
    {
        if (e.DocumentSerialNumber == _doc.RuntimeSerialNumber)
            CancelAndClose();
    }

    private void OnDeleteRhinoObject(object? sender, RhinoObjectEventArgs e)
    {
        if (_closed || _isMutatingLiveObject || _isCommitting ||
            e.TheObject?.Document?.RuntimeSerialNumber != _doc.RuntimeSerialNumber)
            return;

        bool relevant = (_livePreviewId != Guid.Empty && e.ObjectId == _livePreviewId)
            || (_existingCurveId != Guid.Empty && e.ObjectId == _existingCurveId)
            || _definition.ReferencesObject(e.ObjectId);
        if (!relevant)
            return;

        if (!_pendingDeleteCheck)
        {
            _pendingDeleteCheck = true;
            RhinoApp.Idle += OnDeferredDeleteCheck;
        }
    }

    private void OnDeferredDeleteCheck(object? sender, EventArgs e)
    {
        RhinoApp.Idle -= OnDeferredDeleteCheck;
        _pendingDeleteCheck = false;

        if (_closed || _isMutatingLiveObject || _isCommitting)
            return;

        if (_livePreviewId != Guid.Empty && _doc.Objects.FindId(_livePreviewId) is null)
        {
            _livePreviewId = Guid.Empty;
            RhinoApp.WriteLine("FreeformCurveBlend: Active blend preview was deleted; editing session closed.");
            CancelAndClose();
            return;
        }

        if (_existingCurveId != Guid.Empty && _doc.Objects.FindId(_existingCurveId) is null)
        {
            RhinoApp.WriteLine("FreeformCurveBlend: Original blend curve was deleted; editing session closed.");
            CancelAndClose();
            return;
        }

        if (!CurveBlendSolveService.CanSolve(_doc, _definition, out string? missingReason))
        {
            RhinoApp.WriteLine($"FreeformCurveBlend: {missingReason ?? "A referenced parent object was deleted"}; editing session closed.");
            CancelAndClose();
        }
    }

    private void OnDialogParametersChanged(CurveBlendDefinition updated)
    {
        bool geometryChanged = _definition.Side1Anchor != updated.Side1Anchor
            || _definition.Side2Anchor != updated.Side2Anchor
            || _definition.Parameters != updated.Parameters;
        bool historyChanged = _definition.CreateHistory != updated.CreateHistory;
        bool visualOverlayChanged = _definition.ShowControlPolygon != updated.ShowControlPolygon;

        _definition = updated;
        _conduit.Definition = _definition;

        if (geometryChanged || historyChanged)
            PushHistorySnapshot(_definition);

        if (geometryChanged)
        {
            Recompute();
            return;
        }

        if (visualOverlayChanged)
            _doc.Views.Redraw();
    }

    private void OnDialogSliderDragging(CurveBlendDefinition updated)
    {
        _definition = updated;
        _conduit.Definition = _definition;
        ApplyThrottledLiveDrag();
    }

    private void OnViewportHandleEdited(CurveBlendDefinition updated)
    {
        _definition = updated;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition);
        ApplyThrottledLiveDrag();
    }

    private void ApplyThrottledLiveDrag()
    {
        if (_dragThrottle.ElapsedMilliseconds < DragThrottleMs)
        {
            _pendingDragRecompute = true;
            return;
        }

        _dragThrottle.Restart();
        _pendingDragRecompute = false;
        Recompute();
    }

    private void OnDragCompleted()
    {
        if (_pendingDragRecompute)
        {
            _pendingDragRecompute = false;
            Recompute();
        }
        else
        {
            _doc.Views.Redraw();
        }

        PushHistorySnapshot(_definition);
    }

    private void Recompute()
    {
        _currentOutput?.Dispose();
        _currentOutput = null;

        if (CurveBlendSolveService.TrySolve(_doc, _definition, out var output, out var error) && output is not null)
        {
            _currentOutput = output;

            // Keep Side 2 anchor CurveParamT in sync when ClosestPoint resolves a new parameter.
            if (_definition.Parameters.ClosestPoint &&
                _definition.Side2Anchor != output.ResolvedSide2Anchor)
            {
                _definition.Side2Anchor = output.ResolvedSide2Anchor;
            }

            SyncLiveDocumentObject(output.Curve);
            _conduit.Definition = _definition;
            _conduit.Output = output;
            _dialog.UpdateDiagnostics(output, null);
        }
        else
        {
            _conduit.Output = null;
            RemoveTemporaryLivePreview();
            _dialog.UpdateDiagnostics(null, error);
        }

        _doc.Views.Redraw();
    }

    private void CommitAndClose()
    {
        if (_closed || _isCommitting) return;

        if (_pendingDragRecompute)
        {
            _pendingDragRecompute = false;
            Recompute();
        }

        if (_currentOutput is null)
        {
            RhinoApp.WriteLine("FreeformCurveBlend: Cannot commit because the current curve blend failed to solve.");
            return;
        }

        _isCommitting = true;
        RhinoDoc.DeleteRhinoObject -= OnDeleteRhinoObject;
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;
        if (_pendingDeleteCheck)
        {
            RhinoApp.Idle -= OnDeferredDeleteCheck;
            _pendingDeleteCheck = false;
        }

        var preservedModes = CaptureActiveAnalysisModes(_livePreviewId);
        RemoveTemporaryLivePreview();

        // Scheme A (matching Surface Blend): always write CurveBlendDefinition metadata so Query Edit works
        // even when CreateHistory is false; CreateHistory controls live history & Rhino native HistoryRecord.
        _definition.CreateMetadata = true;
        uint undoSerial = _doc.BeginUndoRecord(
            _existingCurveId == Guid.Empty ? "FreeformCurveBlend" : "FreeformCurveBlendEdit");

        try
        {
            Guid committedId = Guid.Empty;
            using var nativeHistory = BlendHistoryManager.BuildCurveHistoryRecord(_doc, _definition);
            _definition.UsesNativeHistory = nativeHistory is not null;

            if (_existingCurveId != Guid.Empty && _doc.Objects.FindId(_existingCurveId) is { } existingObj)
            {
                var attrs = existingObj.Attributes.Duplicate();
                attrs.Visible = true;
                _definition.OwnerObjectId = _existingCurveId;
                _definition.WriteToAttributes(attrs);

                bool keepNative = _definition.UsesNativeHistory && nativeHistory is not null;
                bool preparedCopy = BlendHistoryManager.PrepareObjectForManagedReplace(existingObj, keepNativeHistory: keepNative);

                using var existingRef = new ObjRef(_doc, _existingCurveId);
                if (_doc.Objects.Replace(existingRef, _currentOutput.Curve))
                {
                    var replaced = _doc.Objects.FindId(_existingCurveId);
                    if (replaced is not null)
                    {
                        _doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                        BlendHistoryManager.FinalizeManagedReplaceHistory(replaced, keepNative ? nativeHistory : null);
                    }
                    committedId = _existingCurveId;
                }
                else
                {
                    BlendHistoryManager.RevertPreparedReplace(existingObj, preparedCopy);
                }
            }
            else
            {
                var attrs = _doc.CreateDefaultAttributes();
                committedId = (_definition.UsesNativeHistory && nativeHistory is not null)
                    ? _doc.Objects.AddCurve(_currentOutput.Curve, attrs, nativeHistory, reference: false)
                    : _doc.Objects.AddCurve(_currentOutput.Curve, attrs);
                if (committedId != Guid.Empty)
                {
                    _definition.OwnerObjectId = committedId;
                    var addedObj = _doc.Objects.FindId(committedId);
                    if (addedObj is not null)
                    {
                        var updatedAttrs = addedObj.Attributes.Duplicate();
                        _definition.WriteToAttributes(updatedAttrs);
                        _doc.Objects.ModifyAttributes(addedObj, updatedAttrs, quiet: true);
                        if (_definition.UsesNativeHistory && nativeHistory is not null && !addedObj.HasHistoryRecord())
                            addedObj.SetHistory(nativeHistory);
                    }
                }
            }

            if (committedId != Guid.Empty && preservedModes.Count > 0)
                ApplyAnalysisModes(committedId, preservedModes);

            var m1 = _currentOutput.Metrics.Side1;
            var m2 = _currentOutput.Metrics.Side2;
            RhinoApp.WriteLine(
                $"FreeformCurveBlend Deg={_currentOutput.EffectiveDegree} ({_currentOutput.ControlPoints.Length} CVs) | " +
                $"S1 G0={m1.PositionError:F4}, G1={m1.TangentAngleDeg:F3}°, G2={m1.CurvatureAliasError:F3} | " +
                $"S2 G0={m2.PositionError:F4}, G1={m2.TangentAngleDeg:F3}°, G2={m2.CurvatureAliasError:F3}");
        }
        finally
        {
            _doc.EndUndoRecord(undoSerial);
        }

        if (_existingCurveId != Guid.Empty)
            FreeformBlendPlugin.Instance?.SaveCurveControlOptionsPreferences(_definition);
        else
            FreeformBlendPlugin.Instance?.SaveCurveUserPreferences(_definition, markToolOptionsSaved: true);

        Cleanup();
        _dialog.Close();
    }

    private void CancelAndClose()
    {
        if (_closed) return;
        Cleanup();
        _dialog.Close();
    }

    private bool SyncLiveDocumentObject(NurbsCurve curve)
    {
        bool prevUndo = _doc.UndoRecordingEnabled;
        _isMutatingLiveObject = true;
        _doc.UndoRecordingEnabled = false;
        try
        {
            if (_livePreviewId != Guid.Empty && _doc.Objects.FindId(_livePreviewId) is not null)
            {
                var activeModes = CaptureActiveAnalysisModes(_livePreviewId);
                using var liveRef = new ObjRef(_doc, _livePreviewId);
                bool replaced = _doc.Objects.Replace(liveRef, curve);
                if (replaced)
                {
                    if (activeModes.Count > 0)
                        ApplyAnalysisModes(_livePreviewId, activeModes);
                    return true;
                }
            }

            ObjectAttributes attrs;
            if (_existingCurveId != Guid.Empty && _doc.Objects.FindId(_existingCurveId) is { } origObj)
            {
                attrs = origObj.Attributes.Duplicate();
                attrs.ObjectId = Guid.Empty;
                attrs.UserDictionary.Clear();
                attrs.Visible = true;
            }
            else
            {
                attrs = _doc.CreateDefaultAttributes();
            }

            Guid newId = _doc.Objects.AddCurve(curve, attrs);
            if (newId == Guid.Empty)
                return false;

            _livePreviewId = newId;

            if (_existingCurveId != Guid.Empty)
            {
                var origModes = CaptureActiveAnalysisModes(_existingCurveId);
                if (origModes.Count > 0)
                    ApplyAnalysisModes(_livePreviewId, origModes);
                else
                    InheritParentAnalysisModes(_livePreviewId);
            }
            else
            {
                InheritParentAnalysisModes(_livePreviewId);
            }

            return true;
        }
        finally
        {
            _doc.UndoRecordingEnabled = prevUndo;
            _isMutatingLiveObject = false;
        }
    }

    private List<VisualAnalysisMode> CaptureActiveAnalysisModes(Guid objectId)
    {
        var result = new List<VisualAnalysisMode>();
        if (objectId == Guid.Empty)
            return result;

        var rhObj = _doc.Objects.FindId(objectId);
        if (rhObj is null)
            return result;

        var modes = rhObj.GetActiveVisualAnalysisModes();
        if (modes is not null)
            result.AddRange(modes);

        return result;
    }

    private void ApplyAnalysisModes(Guid objectId, IReadOnlyList<VisualAnalysisMode> modes)
    {
        var rhObj = _doc.Objects.FindId(objectId);
        if (rhObj is null)
            return;

        foreach (var mode in modes)
        {
            if (mode is not null && !rhObj.InVisualAnalysisMode(mode))
                rhObj.EnableVisualAnalysisMode(mode, true);
        }
    }

    private void InheritParentAnalysisModes(Guid targetId)
    {
        var parentModes = new List<VisualAnalysisMode>();
        var seenModes = new HashSet<Guid>();
        var visitedParents = new HashSet<Guid>();

        void CollectFrom(Guid parentId)
        {
            if (parentId == Guid.Empty || !visitedParents.Add(parentId)) return;
            var pObj = _doc.Objects.FindId(parentId);
            var modes = pObj?.GetActiveVisualAnalysisModes();
            if (modes is null) return;
            foreach (var m in modes)
            {
                if (m is not null && seenModes.Add(m.Id))
                    parentModes.Add(m);
            }
        }

        CollectFrom(_definition.Side1Anchor.ObjectId);
        CollectFrom(_definition.Side2Anchor.ObjectId);

        if (parentModes.Count > 0)
            ApplyAnalysisModes(targetId, parentModes);
    }

    private void RemoveTemporaryLivePreview()
    {
        if (_livePreviewId == Guid.Empty)
            return;

        bool prevUndo = _doc.UndoRecordingEnabled;
        _isMutatingLiveObject = true;
        _doc.UndoRecordingEnabled = false;
        try
        {
            var liveObj = _doc.Objects.FindId(_livePreviewId);
            if (liveObj is not null)
            {
                // Delete with UndoRecordingEnabled = false and WITHOUT calling Purge()
                // so Rhino's document Undo stack remains 100% intact.
                _doc.Objects.Delete(liveObj, quiet: true, ignoreModes: true);
            }
        }
        finally
        {
            _doc.UndoRecordingEnabled = prevUndo;
            _isMutatingLiveObject = false;
            _livePreviewId = Guid.Empty;
        }
    }

    private void Cleanup()
    {
        if (_closed) return;
        _closed = true;

        RhinoDoc.CloseDocument -= OnDocumentClosed;
        RhinoDoc.DeleteRhinoObject -= OnDeleteRhinoObject;
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;
        if (_pendingDeleteCheck)
        {
            RhinoApp.Idle -= OnDeferredDeleteCheck;
            _pendingDeleteCheck = false;
        }

        _mouseCallback.Enabled = false;
        _conduit.Enabled = false;
        _conduit.Output = null;
        _conduit.ActiveOsnapHit = null;
        _conduit.HiddenOriginalCurveId = Guid.Empty;
        _conduit.Dispose();

        RemoveTemporaryLivePreview();

        _currentOutput?.Dispose();
        _currentOutput = null;

        ActiveSessionManager.Unregister(this);
        if (ReferenceEquals(_activeSession, this))
            _activeSession = null;

        _doc.Views.Redraw();
    }

    public void Dispose() => Cleanup();
}
