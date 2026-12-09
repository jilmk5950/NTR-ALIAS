using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Text;
using Eto.Forms;
using FreeformBlend.Core.Models;
using FreeformBlend.Core.Solver;
using FreeformBlend.Rhino.Geometry;
using FreeformBlend.Rhino.Persistence;
using FreeformBlend.Rhino.Shared;
using FreeformBlend.Rhino.UI;
using Rhino;
using Rhino.Commands;
using Rhino.Display;
using Rhino.DocObjects;
using Rhino.Geometry;

namespace FreeformBlend.Rhino.Interaction;

/// <summary>
/// Coordinates a live interactive Freeform Blend creation or Query Edit session:
/// maintains a live RhinoObject in the document (so native Zebra, EMap, CurvatureAnalysis,
/// EdgeContinuity, and CurvatureGraph work in real time), owns the overlay DisplayConduit,
/// MouseCallback, and Alias-style modeless Eto.Forms control window, reacts live to parent
/// surface edits, and commits with a single clean Undo record.
/// </summary>
public sealed class BlendEditSession : IInteractiveToolSession, IDisposable
{
    private static BlendEditSession? _activeSession;
    private static long _lastViewportKeyboardConfirmTick;

    private const long DragThrottleMs = 24;
    private const int MaxSessionHistory = 64;

    private readonly record struct SessionHistorySnapshot(
        BlendParameters Parameters,
        List<BoundarySegmentRef> Side1Segments,
        List<BoundarySegmentRef> Side2Segments);

    private readonly RhinoDoc _doc;
    private readonly Guid _existingBlendId;
    private readonly BlendDefinition _initialDefinition;
    private readonly BlendDisplayConduit _conduit;
    private readonly BlendHandleMouseCallback _mouseCallback;
    private readonly FreeformBlendDialog _dialog;
    private readonly BlendBoundaryCache _boundaryCache = new();
    private readonly Stopwatch _dragThrottle = Stopwatch.StartNew();
    private readonly List<SessionHistorySnapshot> _paramHistory = new();
    private readonly Dictionary<Guid, Brep> _activePreTrimParents = new();
    private readonly Dictionary<Guid, Guid> _trimPreviewIdsByParent = new();
    private readonly HashSet<Guid> _previewShowingPreTrimIds = new();
    private int _historyIndex = -1;

    private BlendDefinition _definition;
    private RhinoBlendOutput? _currentOutput;
    private Guid _livePreviewId;
    private bool _isMutatingLiveObject;
    private bool _isCommitting;
    private bool _pendingDeleteCheck;
    private bool _pendingReleaseRecompute;
    private bool _isDraggingTrimBoundaryHandle;
    private bool _typingCommandInRhino;
    private bool _closed;

    public static Guid ActiveEditedBlendId => _activeSession is { _closed: false, _isCommitting: false } s
        ? s._existingBlendId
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

    private BlendEditSession(RhinoDoc doc, BlendDefinition initialDefinition, Guid existingBlendId)
    {
        _doc = doc;
        _existingBlendId = existingBlendId;
        _initialDefinition = initialDefinition.Clone();
        _definition = initialDefinition.Clone();

        if (existingBlendId != Guid.Empty)
        {
            _activePreTrimParents = BlendDefinition.BuildValidatedPreTrimOverrides(doc, _initialDefinition, logDiagnostics: true);
            _definition.TrimSide1 = _initialDefinition.Side1PreTrim is { ParentObjectId: var p1 } && _activePreTrimParents.ContainsKey(p1);
            _definition.TrimSide2 = _initialDefinition.Side2PreTrim is { ParentObjectId: var p2 } && _activePreTrimParents.ContainsKey(p2);
            if (!_definition.TrimSide1) _definition.Side1PreTrim = null;
            if (!_definition.TrimSide2) _definition.Side2PreTrim = null;
        }
        else
        {
            _definition.TrimSide1 = false;
            _definition.TrimSide2 = false;
        }

        _conduit = new BlendDisplayConduit
        {
            Definition = _definition,
            ModelAbsoluteTolerance = doc.ModelAbsoluteTolerance
        };
        _mouseCallback = new BlendHandleMouseCallback(
            _doc,
            _conduit,
            () => _definition.Clone(),
            GetExcludedOsnapObjectIds,
            OnViewportHandleEdited,
            OnViewportHandleDragEnded,
            CommitAndClose,
            () =>
            {
                SyncCvStatusToDialog();
                _doc.Views.Redraw();
            },
            () => _activePreTrimParents,
            OnViewportHandleDragStarted);

        _dialog = new FreeformBlendDialog(_definition, isEditMode: existingBlendId != Guid.Empty);
        _dialog.ParametersChanged += OnDialogParametersChanged;
        _dialog.SliderDragging += OnDialogSliderDragging;
        _dialog.SliderDragCompleted += OnViewportHandleDragEnded;
        _dialog.SensitivityChanged += OnDialogSensitivityChanged;
        _dialog.SmoothCvsRequested += OnSmoothCvsRequested;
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
    Guid IInteractiveToolSession.ActiveEditedObjectId => !_closed && !_isCommitting ? _existingBlendId : Guid.Empty;
    void IInteractiveToolSession.CancelAndClose() => CancelAndClose();
    void IInteractiveToolSession.NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds) =>
        NotifyParentsChanged(docSerial, changedIds);

    public static void Start(RhinoDoc doc, BlendDefinition initialDefinition, Guid existingBlendId = default)
    {
        ActiveSessionManager.CancelActiveSession();
        _activeSession?.CancelAndClose();

        var session = new BlendEditSession(doc, initialDefinition, existingBlendId);
        _activeSession = session;
        ActiveSessionManager.RegisterActive(session);
        session.Begin();
    }

    internal static bool IsTrackingParent(uint docSerial, Guid objectId)
    {
        var s = _activeSession;
        if (s is null || s._closed || s._doc.RuntimeSerialNumber != docSerial)
            return false;

        return s._definition.ReferencesObject(objectId);
    }

    internal static void NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        var s = _activeSession;
        if (s is null || s._closed || s._doc.RuntimeSerialNumber != docSerial)
            return;

        if (s._definition.ReferencesAny(changedIds))
        {
            foreach (Guid cid in changedIds)
            {
                if (s._activePreTrimParents.Remove(cid, out Brep? stale))
                    stale.Dispose();
                if (s._definition.Side1PreTrim?.ParentObjectId == cid)
                    s._definition.Side1PreTrim = null;
                if (s._definition.Side2PreTrim?.ParentObjectId == cid)
                    s._definition.Side2PreTrim = null;
            }
            s._boundaryCache.Invalidate();
            s.Recompute(syncLiveDocument: true);
        }
    }

    private void Begin()
    {
        BlendHistoryManager.Start();

        // In Query Edit mode, hide the existing committed blend purely via DisplayConduit.ObjectCulling
        // instead of mutating it in doc.Objects — this keeps its Rhino RuntimeSerialNumber and entire
        // Ctrl+Z Undo chain 100% intact until CommitAndClose() runs inside a real Undo record!
        _conduit.HiddenOriginalBlendId = _existingBlendId;

        _conduit.Enabled = true;
        _mouseCallback.Enabled = true;
        RhinoDoc.CloseDocument += OnDocumentClosed;
        RhinoDoc.DeleteRhinoObject += OnDeleteRhinoObject;
        RhinoApp.KeyboardEvent += OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed += OnRhinoEscapeKeyPressed;
        PushHistorySnapshot(_definition);
        Recompute();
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

        // Ignore Ctrl/Alt shortcuts (e.g. Ctrl+Z, Ctrl+S).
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
                // User finished typing a Rhino command or IME composition (e.g. "Zebra" + Space/Enter); do not confirm blend!
                _typingCommandInRhino = false;
                return;
            }

            // Only confirm when Win32 keyboard focus is actually inside Rhino's viewport / main view frame
            // (never when typing in an edit box, docked Layer/Properties panel, or dropdown popup).
            if (!IsFocusInRhinoViewport())
                return;

            _lastViewportKeyboardConfirmTick = Stopwatch.GetTimestamp();
            Application.Instance.AsyncInvoke(CommitAndClose);
            return;
        }

        if (!IsFocusInRhinoViewport())
            return;

        // Track IME composition, backspace editing, and printable command characters typed into Rhino's command line.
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

        // Reject any focused edit control, list/tree/combo/button, or docked Eto/WPF/WinForms panel container.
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

        FreeformBlendPlugin.Instance?.ResetUserPreferences();

        bool side1HasSurface = _definition.Side1Segments.Exists(s => s.HasSupportSurface);
        bool side2HasSurface = _definition.Side2Segments.Exists(s => s.HasSupportSurface);
        bool isMultiChain = _definition.Side1Segments.Count > 1 || _definition.Side2Segments.Count > 1;
        bool keepFlip1 = _definition.Parameters.FlipSide1Direction;
        bool keepFlip2 = _definition.Parameters.FlipSide2Direction;

        FreeformBlend.Rhino.Commands.FreeformBlendCommand.ProbeInitialUStructure(
            _doc, _definition.Side1Segments, _definition.Side2Segments, keepFlip2,
            out int defaultUDeg, out int defaultUSpans, out var defaultStructure);

        var resetParams = new BlendParameters
        {
            Side1Continuity = side1HasSurface ? ContinuityOrder.G2 : ContinuityOrder.G0,
            Side2Continuity = side2HasSurface ? ContinuityOrder.G2 : ContinuityOrder.G0,
            ExplicitControl = !isMultiChain,
            SurfaceStructure = defaultStructure,
            OutputType = isMultiChain ? BlendOutputType.MultipleSurfaces : BlendOutputType.SingleSurface,
            BezierSurfaces = false,
            InteriorFlow = InteriorFlowMode.Free,
            UDegree = defaultUDeg,
            USpans = defaultUSpans,
            VSpans = 1,
            FlipSide1Direction = keepFlip1,
            FlipSide2Direction = keepFlip2,
            FlipSide1Tangent = false,
            FlipSide2Tangent = false
        };
        int defaultVDeg = System.Math.Clamp(resetParams.MinimumVDegree(side1HasSurface, side2HasSurface), 1, 9);

        var fresh = new BlendDefinition
        {
            OwnerObjectId = _definition.OwnerObjectId,
            Side1Segments = new List<BoundarySegmentRef>(_definition.Side1Segments),
            Side2Segments = new List<BoundarySegmentRef>(_definition.Side2Segments),
            Side1PreTrim = _definition.Side1PreTrim,
            Side2PreTrim = _definition.Side2PreTrim,
            Parameters = resetParams with { VDegree = defaultVDeg }
        };

        _definition = fresh;
        _conduit.Definition = _definition;
        _conduit.ClearSelectedCvs();
        _conduit.HoveredCvU = -1;
        _conduit.HoveredCvV = -1;
        _boundaryCache.Invalidate();
        _dialog.SyncFromDefinition(_definition);
        PushHistorySnapshot(_definition);
        Recompute(syncLiveDocument: true);
    }

    private void PushHistorySnapshot(BlendDefinition def)
    {
        var snapshot = new SessionHistorySnapshot(
            CloneParameters(def.Parameters),
            new List<BoundarySegmentRef>(def.Side1Segments),
            new List<BoundarySegmentRef>(def.Side2Segments));

        if (_historyIndex >= 0 && _historyIndex < _paramHistory.Count &&
            AreSnapshotsEqual(_paramHistory[_historyIndex], snapshot))
        {
            UpdateUndoRedoButtons();
            return;
        }

        // Discard any redo tail once a new edit branches off.
        if (_historyIndex + 1 < _paramHistory.Count)
            _paramHistory.RemoveRange(_historyIndex + 1, _paramHistory.Count - (_historyIndex + 1));

        _paramHistory.Add(snapshot);
        if (_paramHistory.Count > MaxSessionHistory)
            _paramHistory.RemoveAt(0);

        _historyIndex = _paramHistory.Count - 1;
        UpdateUndoRedoButtons();
    }

    private void OnSessionUndoRequested()
    {
        if (_closed || _isCommitting || _historyIndex <= 0)
            return;

        _historyIndex--;
        ApplyHistoryEntry(_paramHistory[_historyIndex]);
    }

    private void OnSessionRedoRequested()
    {
        if (_closed || _isCommitting || _historyIndex < 0 || _historyIndex >= _paramHistory.Count - 1)
            return;

        _historyIndex++;
        ApplyHistoryEntry(_paramHistory[_historyIndex]);
    }

    private void ApplyHistoryEntry(SessionHistorySnapshot target)
    {
        _pendingReleaseRecompute = false;
        _conduit.IsDraggingWireframe = false;
        _definition.Parameters = CloneParameters(target.Parameters);
        _definition.Side1Segments = new List<BoundarySegmentRef>(target.Side1Segments);
        _definition.Side2Segments = new List<BoundarySegmentRef>(target.Side2Segments);
        _boundaryCache.Invalidate();
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition);
        UpdateUndoRedoButtons();
        Recompute(syncLiveDocument: true);
    }

    private static bool AreSnapshotsEqual(SessionHistorySnapshot a, SessionHistorySnapshot b)
    {
        if (!AreParametersEqual(a.Parameters, b.Parameters))
            return false;
        return AreSegmentListsEqual(a.Side1Segments, b.Side1Segments)
            && AreSegmentListsEqual(a.Side2Segments, b.Side2Segments);
    }

    private static bool AreSegmentListsEqual(IReadOnlyList<BoundarySegmentRef> a, IReadOnlyList<BoundarySegmentRef> b)
    {
        if (a.Count != b.Count)
            return false;
        for (int i = 0; i < a.Count; i++)
        {
            if (a[i] != b[i])
                return false;
        }
        return true;
    }

    private void UpdateUndoRedoButtons()
    {
        bool canUndo = _historyIndex > 0;
        bool canRedo = _historyIndex >= 0 && _historyIndex < _paramHistory.Count - 1;
        _dialog.UpdateUndoRedoState(canUndo, canRedo);
    }

    private static BlendParameters CloneParameters(BlendParameters p) => p with
    {
        CustomCvOffsets = p.CustomCvOffsets is { Count: > 0 }
            ? new List<CvOffsetEntry>(p.CustomCvOffsets)
            : null
    };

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

        // NOTE: Rhino's ObjectTable.Replace() synchronously fires DeleteRhinoObject for the old object
        // before adding its replacement! Never close UI or mutate doc.Objects synchronously inside this
        // callback; defer the existence check to RhinoApp.Idle so real Deletes are cleanly distinguished
        // from Replace operations (e.g. moving/editing parent surfaces).
        bool relevant = (_livePreviewId != Guid.Empty && e.ObjectId == _livePreviewId)
            || (_existingBlendId != Guid.Empty && e.ObjectId == _existingBlendId)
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
            RhinoApp.WriteLine("FreeformBlend: Active blend preview was deleted; editing session closed.");
            CancelAndClose();
            return;
        }

        if (_existingBlendId != Guid.Empty && _doc.Objects.FindId(_existingBlendId) is null)
        {
            RhinoApp.WriteLine("FreeformBlend: Original blend surface was deleted; editing session closed.");
            CancelAndClose();
            return;
        }

        foreach (var seg in _definition.Side1Segments)
        {
            if (_doc.Objects.FindId(seg.ObjectId) is null)
            {
                RhinoApp.WriteLine("FreeformBlend: A referenced Side 1 parent surface was deleted; editing session closed.");
                CancelAndClose();
                return;
            }
        }

        foreach (var seg in _definition.Side2Segments)
        {
            if (_doc.Objects.FindId(seg.ObjectId) is null)
            {
                RhinoApp.WriteLine("FreeformBlend: A referenced Side 2 parent surface was deleted; editing session closed.");
                CancelAndClose();
                return;
            }
        }
    }

    private void OnDialogParametersChanged(BlendDefinition updated)
    {
        bool geometryChanged = !AreParametersEqual(_definition.Parameters, updated.Parameters);
        bool trimChanged = _definition.TrimSide1 != updated.TrimSide1
            || _definition.TrimSide2 != updated.TrimSide2;
        bool visualOverlayChanged = _definition.ShowControlPolygon != updated.ShowControlPolygon
            || _definition.ShowContinuityLabels != updated.ShowContinuityLabels
            || _definition.G2Metric != updated.G2Metric;

        _definition = updated;
        _conduit.Definition = _definition;

        if (geometryChanged)
        {
            PushHistorySnapshot(_definition);
            Recompute(syncLiveDocument: true);
            return;
        }

        if (trimChanged)
        {
            SyncTrimPreviewObjects();
            _doc.Views.Redraw();
            return;
        }

        // Pure UI/control-option tweaks (Sensitivity, Drag Update, Display toggles) never rebuild geometry!
        if (visualOverlayChanged)
        {
            _dialog.UpdateDiagnostics(_currentOutput, null);
            SyncCvStatusToDialog();
            _doc.Views.Redraw();
        }
    }

    private void OnDialogSensitivityChanged(double sensitivity)
    {
        _definition.DragSensitivity = System.Math.Clamp(sensitivity, 0.0, 100.0);
        _conduit.Definition = _definition;
    }

    private void OnDialogSliderDragging(BlendDefinition updated)
    {
        bool trimBoundaryChanged = _definition.Parameters.Side1Parameter != updated.Parameters.Side1Parameter
            || _definition.Parameters.Side2Parameter != updated.Parameters.Side2Parameter
            || _definition.Parameters.Side1RangeStart != updated.Parameters.Side1RangeStart
            || _definition.Parameters.Side1RangeEnd != updated.Parameters.Side1RangeEnd
            || _definition.Parameters.Side2RangeStart != updated.Parameters.Side2RangeStart
            || _definition.Parameters.Side2RangeEnd != updated.Parameters.Side2RangeEnd;

        _definition = updated;
        _conduit.Definition = _definition;

        if (trimBoundaryChanged && !_isDraggingTrimBoundaryHandle &&
            (_definition.TrimSide1 || _definition.TrimSide2 || _activePreTrimParents.Count > 0))
        {
            _isDraggingTrimBoundaryHandle = true;
            SyncTrimPreviewObjects();
        }

        ApplyThrottledDragUpdate();
    }

    private void ApplyThrottledDragUpdate()
    {
        switch (_definition.DragUpdate)
        {
            case DragUpdateMode.OnRelease:
                _pendingReleaseRecompute = true;
                _doc.Views.Redraw();
                break;

            case DragUpdateMode.WireframeOnDrag:
                _pendingReleaseRecompute = true;
                if (_dragThrottle.ElapsedMilliseconds < DragThrottleMs)
                    return;
                _dragThrottle.Restart();
                _conduit.IsDraggingWireframe = true;
                Recompute(syncLiveDocument: false);
                break;

            default: // DragUpdateMode.Live
                if (_dragThrottle.ElapsedMilliseconds < DragThrottleMs)
                {
                    _pendingReleaseRecompute = true;
                    return;
                }
                _dragThrottle.Restart();
                _conduit.IsDraggingWireframe = false;
                _pendingReleaseRecompute = false;
                Recompute(syncLiveDocument: true);
                break;
        }
    }

    private static bool AreParametersEqual(BlendParameters a, BlendParameters b)
    {
        if (ReferenceEquals(a, b))
            return true;

        // Compare value fields (excluding CustomCvOffsets reference) first, then compare list elements.
        if (a with { CustomCvOffsets = null } != b with { CustomCvOffsets = null })
            return false;

        var listA = a.CustomCvOffsets;
        var listB = b.CustomCvOffsets;
        if (ReferenceEquals(listA, listB))
            return true;
        if (listA is null || listB is null || listA.Count != listB.Count)
            return false;

        for (int i = 0; i < listA.Count; i++)
        {
            if (listA[i] != listB[i])
                return false;
        }
        return true;
    }

    private static bool IsTrimBoundaryHandle(BlendHandleId hit) =>
        hit is BlendHandleId.ShortPathS1Start or BlendHandleId.ShortPathS1End or BlendHandleId.ShortPathS1Mid
            or BlendHandleId.ShortPathS2Start or BlendHandleId.ShortPathS2End or BlendHandleId.ShortPathS2Mid
            or BlendHandleId.Side1ParamStart or BlendHandleId.Side1ParamEnd
            or BlendHandleId.Side2ParamStart or BlendHandleId.Side2ParamEnd
            or BlendHandleId.Side1RangeStart or BlendHandleId.Side1RangeEnd
            or BlendHandleId.Side2RangeStart or BlendHandleId.Side2RangeEnd;

    private void OnViewportHandleDragStarted(BlendHandleId hit)
    {
        if (!IsTrimBoundaryHandle(hit))
            return;

        if (_definition.TrimSide1 || _definition.TrimSide2 || _activePreTrimParents.Count > 0)
        {
            _isDraggingTrimBoundaryHandle = true;
            SyncTrimPreviewObjects();
            _doc.Views.Redraw();
        }
    }

    private void OnViewportHandleEdited(BlendDefinition updated)
    {
        _definition = updated;
        _conduit.Definition = _definition;
        _dialog.SyncFromDefinition(_definition);
        ApplyThrottledDragUpdate();
    }

    private void SyncCvStatusToDialog() =>
        _dialog.UpdateCvStatus(_conduit.GetActiveCvStatusText());

    private void OnViewportHandleDragEnded()
    {
        bool wasDraggingTrimHandle = _isDraggingTrimBoundaryHandle;
        _isDraggingTrimBoundaryHandle = false;
        _conduit.IsDraggingWireframe = false;
        PushHistorySnapshot(_definition);
        if (_pendingReleaseRecompute)
        {
            _pendingReleaseRecompute = false;
            Recompute(syncLiveDocument: true);
        }
        else
        {
            if (wasDraggingTrimHandle)
                SyncTrimPreviewObjects();
            SyncCvStatusToDialog();
            _doc.Views.Redraw();
        }
    }

    private void OnSmoothCvsRequested()
    {
        if (_currentOutput is null ||
            _definition.Parameters.BlendControl != BlendControlMode.Custom ||
            _currentOutput.SolveResult.PatchSurfaces is { Count: > 1 })
            return;

        var p = _definition.Parameters;
        var surf = _currentOutput.SolveResult.Surface;
        var smoothedOffsets = SingleSpanBlendSolver.SmoothCustomCvNet(
            _currentOutput.Side1Input,
            _currentOutput.Side2Input,
            p,
            _currentOutput.SolveResult,
            relaxFactor: 0.45);

        _definition.Parameters = p with
        {
            CustomCvGridUCount = surf.UCount,
            CustomCvGridVCount = surf.VCount,
            CustomCvOffsets = smoothedOffsets
        };
        _dialog.SyncFromDefinition(_definition);
        PushHistorySnapshot(_definition);
        Recompute();
    }

    private void Recompute(bool syncLiveDocument = true)
    {
        int prevUCount = _currentOutput?.SolveResult.Surface.UCount ?? 0;
        int prevVCount = _currentOutput?.SolveResult.Surface.VCount ?? 0;

        _currentOutput?.Dispose();
        _currentOutput = null;

        if (BlendSolveService.TrySolve(_doc, _definition, out var output, out var error, _boundaryCache, _activePreTrimParents) && output is not null)
        {
            var r = output.SolveResult;
            int newUCount = r.Surface.UCount;
            int newVCount = r.Surface.VCount;

            // When degree/spans changed the CV grid size, clear any stale CV selection gizmo
            // and commit the smoothly remapped CustomCvOffsets to the new grid dimensions!
            bool gridChanged = (prevUCount > 0 && (prevUCount != newUCount || prevVCount != newVCount));
            if (gridChanged)
            {
                _conduit.ClearSelectedCvs();
                _conduit.HoveredCvU = -1;
                _conduit.HoveredCvV = -1;
                _conduit.ActiveCvU = -1;
                _conduit.ActiveCvV = -1;
            }

            var p = _definition.Parameters;
            if (r.PatchSurfaces is not { Count: > 1 } &&
                p.BlendControl == BlendControlMode.Custom &&
                p.CustomCvOffsets is { Count: > 0 } &&
                p.CustomCvGridUCount >= 2 && p.CustomCvGridVCount >= 2 &&
                (p.CustomCvGridUCount != newUCount || p.CustomCvGridVCount != newVCount))
            {
                var remapped = SingleSpanBlendSolver.RemapCustomCvOffsets(
                    p.CustomCvOffsets,
                    p.CustomCvGridUCount, p.CustomCvGridVCount,
                    newUCount, newVCount,
                    r.EffectiveUDegree, r.EffectiveUSpans,
                    r.EffectiveVDegree, r.EffectiveVSpans);

                _definition.Parameters = p with
                {
                    CustomCvGridUCount = newUCount,
                    CustomCvGridVCount = newVCount,
                    CustomCvOffsets = remapped
                };
                _dialog.SyncFromDefinition(_definition);
            }

            _currentOutput = output;
            if (syncLiveDocument)
            {
                bool liveSynced = SyncLiveDocumentObject(output.Brep);
                _conduit.HasLiveDocumentObject = liveSynced;
            }
            _conduit.Definition = _definition;
            _conduit.Output = output;
            if (syncLiveDocument)
                SyncTrimPreviewObjects();
            _dialog.UpdateDiagnostics(output, null);
        }
        else
        {
            _conduit.Output = null;
            if (syncLiveDocument)
            {
                RemoveTemporaryLivePreview();
                _conduit.HasLiveDocumentObject = false;
                SyncTrimPreviewObjects();
            }
            _dialog.UpdateDiagnostics(null, error);
        }

        SyncCvStatusToDialog();
        _doc.Views.Redraw();
    }

    private void CommitAndClose()
    {
        if (_closed || _isCommitting) return;

        // If a deferred drag solve is pending, recompute before committing.
        if (_pendingReleaseRecompute)
        {
            _pendingReleaseRecompute = false;
            Recompute(syncLiveDocument: true);
        }

        if (_currentOutput is null)
        {
            RhinoApp.WriteLine("FreeformBlend: Cannot commit because the current blend failed to solve.");
            return;
        }

        // Prevent any re-entrant document/delete/keyboard callbacks from firing during commit Replace/Trim operations.
        _isCommitting = true;
        RhinoDoc.DeleteRhinoObject -= OnDeleteRhinoObject;
        RhinoApp.KeyboardEvent -= OnRhinoKeyboardEvent;
        RhinoApp.EscapeKeyPressed -= OnRhinoEscapeKeyPressed;
        if (_pendingDeleteCheck)
        {
            RhinoApp.Idle -= OnDeferredDeleteCheck;
            _pendingDeleteCheck = false;
        }

        // Capture active visual analysis modes (Zebra, EMap, CurvatureAnalysis) from the live preview object
        // before removing it silently (without Purge, so Rhino's Undo stack is never corrupted).
        var preservedModes = CaptureActiveAnalysisModes(_livePreviewId);
        RemoveTemporaryLivePreview();
        RemoveAllTrimPreviews();

        uint undoSerial = _doc.BeginUndoRecord(_existingBlendId == Guid.Empty ? "FreeformBlend" : "FreeformBlendEdit");
        try
        {
            // Apply per-side parent surface trim or restore pre-trim snapshots when requested by S1/S2 Trim checkboxes.
            // Suppress BlendHistoryManager during parent auto-trim so it doesn't re-solve the brand-new blend we are committing.
            _isMutatingLiveObject = true;
            try
            {
                ApplyTrimOrRestoreIfRequested();
            }
            finally
            {
                _isMutatingLiveObject = false;
            }

            Guid committedId = Guid.Empty;
            using var nativeHistory = BlendHistoryManager.BuildSurfaceHistoryRecord(_doc, _definition);
            _definition.UsesNativeHistory = nativeHistory is not null;

            if (_existingBlendId != Guid.Empty && _doc.Objects.FindId(_existingBlendId) is { } existingObj)
            {
                _definition.OwnerObjectId = _existingBlendId;
                var attrs = existingObj.Attributes.Duplicate();
                attrs.Visible = true;
                _definition.WriteToAttributes(attrs);

                bool hadNativeHistory = existingObj.CopyHistoryOnReplace();
                bool parentsChanged = !HaveSameParentIds(_initialDefinition, _definition);

                using var existingRef = new ObjRef(_doc, _existingBlendId);
                if (_doc.Objects.Replace(existingRef, _currentOutput.Brep))
                {
                    var replaced = _doc.Objects.FindId(_existingBlendId);
                    if (replaced is not null)
                    {
                        _doc.Objects.ModifyAttributes(replaced, attrs, quiet: true);
                        if (nativeHistory is not null)
                        {
                            // Preserve the HistoryRecord already inherited via CopyOnReplaceObject when
                            // parents are unchanged, avoiding redundant SetHistory churn in the same Undo record.
                            if (!hadNativeHistory || !replaced.CopyHistoryOnReplace() || parentsChanged)
                                replaced.SetHistory(nativeHistory);
                        }
                        else if (hadNativeHistory || replaced.CopyHistoryOnReplace())
                        {
                            replaced.DeleteHistoryRecord();
                        }
                    }
                    committedId = _existingBlendId;
                }
            }
            else
            {
                var attrs = _doc.CreateDefaultAttributes();
                _definition.WriteToAttributes(attrs);
                committedId = nativeHistory is not null
                    ? _doc.Objects.AddBrep(_currentOutput.Brep, attrs, nativeHistory, reference: false)
                    : _doc.Objects.AddBrep(_currentOutput.Brep, attrs);
                if (committedId != Guid.Empty)
                {
                    _definition.OwnerObjectId = committedId;
                    var addedObj = _doc.Objects.FindId(committedId);
                    if (addedObj is not null)
                    {
                        var updatedAttrs = addedObj.Attributes.Duplicate();
                        _definition.WriteToAttributes(updatedAttrs);
                        _doc.Objects.ModifyAttributes(addedObj, updatedAttrs, quiet: true);
                        if (nativeHistory is not null && !addedObj.CopyHistoryOnReplace())
                            addedObj.SetHistory(nativeHistory);
                    }
                }
            }

            if (committedId != Guid.Empty && preservedModes.Count > 0)
                ApplyAnalysisModes(committedId, preservedModes);

            var r = _currentOutput.SolveResult;
            string FormatG2(BoundaryContinuityMetrics m) => _definition.G2Metric == G2MetricMode.AliasNormalized
                ? $"{m.MaxCurvatureAliasError:F3}"
                : $"{m.MaxCurvatureRelativeError * 100:F2}%";

            string structureSummary;
            if (r.PatchSurfaces is { Count: > 1 } ps)
            {
                bool allBez = true;
                foreach (var patch in ps)
                {
                    if (!patch.IsSingleSpan) { allBez = false; break; }
                }
                structureSummary = $"Multiple ({ps.Count} {(allBez ? "Bezier" : "Multi-Span")}) U(deg={r.EffectiveUDegree}) V(deg={r.EffectiveVDegree})";
            }
            else
            {
                string exactInfo = (r.UsedExactCvSide1, r.UsedExactCvSide2) switch
                {
                    (true, true) => "[Exact CV] ",
                    (true, false) => "[Exact S1] ",
                    (false, true) => "[Exact S2] ",
                    _ => ""
                };
                structureSummary = $"{exactInfo}{(r.Surface.IsSingleSpan ? "Single-Span" : "Multi-Span")} " +
                    $"U(deg={r.EffectiveUDegree}, spans={r.EffectiveUSpans}) V(deg={r.EffectiveVDegree}, spans={r.EffectiveVSpans})";
            }

            string seamSummary = r.InterPatchMetrics is { } im
                ? $" | Seam G0={im.MaxPositionError:F4}, G1={im.MaxTangentAngleDeg:F3}°, G2={FormatG2(im)}"
                : "";

            RhinoApp.WriteLine(
                $"FreeformBlend {structureSummary} | " +
                $"S1 G0={r.Side1Metrics.MaxPositionError:F4}, G1={r.Side1Metrics.MaxTangentAngleDeg:F3}°, G2={FormatG2(r.Side1Metrics)} | " +
                $"S2 G0={r.Side2Metrics.MaxPositionError:F4}, G1={r.Side2Metrics.MaxTangentAngleDeg:F3}°, G2={FormatG2(r.Side2Metrics)}{seamSummary}");
        }
        finally
        {
            _doc.EndUndoRecord(undoSerial);
        }

        if (_existingBlendId != Guid.Empty)
        {
            // In Query Edit mode, preserve Control Options without overwriting global new-blend tool defaults.
            FreeformBlendPlugin.Instance?.SaveControlOptionsPreferences(_definition);
        }
        else
        {
            bool side1HasSurface = _definition.Side1Segments.Exists(s => s.HasSupportSurface);
            bool side2HasSurface = _definition.Side2Segments.Exists(s => s.HasSupportSurface);
            FreeformBlendPlugin.Instance?.SaveUserPreferences(
                _definition,
                markToolOptionsSaved: true,
                side1HasSurface: side1HasSurface,
                side2HasSurface: side2HasSurface);
        }
        Cleanup();
        _dialog.Close();
    }

    private static bool HaveSameParentIds(BlendDefinition a, BlendDefinition b)
    {
        var idsA = CollectParentIds(a);
        var idsB = CollectParentIds(b);
        return idsA.SetEquals(idsB);
    }

    private static HashSet<Guid> CollectParentIds(BlendDefinition def)
    {
        var ids = new HashSet<Guid>();
        foreach (var seg in def.Side1Segments)
        {
            if (seg.ObjectId != Guid.Empty) ids.Add(seg.ObjectId);
            if (seg.SupportObjectId != Guid.Empty) ids.Add(seg.SupportObjectId);
        }
        foreach (var seg in def.Side2Segments)
        {
            if (seg.ObjectId != Guid.Empty) ids.Add(seg.ObjectId);
            if (seg.SupportObjectId != Guid.Empty) ids.Add(seg.SupportObjectId);
        }
        return ids;
    }

    private sealed class PendingParentReplacement : IDisposable
    {
        public required Guid ParentId { get; init; }
        public required Brep SourcePreTrimBrep { get; init; }
        public required Brep ResultBrep { get; init; }
        public bool IsRestoredUntrimmed { get; init; }
        public bool TrimmedBySide1 { get; init; }
        public bool TrimmedBySide2 { get; init; }
        public Curve? RematchCurveSide1 { get; init; }
        public Curve? RematchCurveSide2 { get; init; }
        public List<(bool IsSide1, int OrigEdgeIndex, Curve ContactCurve)>? ChainRematches { get; init; }

        public void Dispose()
        {
            SourcePreTrimBrep.Dispose();
            ResultBrep.Dispose();
            RematchCurveSide1?.Dispose();
            RematchCurveSide2?.Dispose();
        }
    }

    private void ApplyTrimOrRestoreIfRequested()
    {
        if (_currentOutput is null || (!_definition.TrimSide1 && !_definition.TrimSide2 && _activePreTrimParents.Count == 0))
            return;

        bool side1HasCos = _definition.Side1Segments.Exists(s => s.IsCurveOnSurface);
        bool side2HasCos = _definition.Side2Segments.Exists(s => s.IsCurveOnSurface);

        var plan = ComputePendingParentTrimPlan(
            reportWarnings: true,
            out int expectedSide1, out int expectedSide2,
            out int succeededSide1, out int succeededSide2);

        Guid? trimmedCosParent1 = null;
        Guid? trimmedCosParent2 = null;
        PendingParentReplacement? itemForCos1 = null;
        PendingParentReplacement? itemForCos2 = null;

        try
        {
            foreach (var item in plan)
            {
                var preservedModes = CaptureActiveAnalysisModes(item.ParentId);
                using var parentRef = new ObjRef(_doc, item.ParentId);
                if (!_doc.Objects.Replace(parentRef, item.ResultBrep))
                {
                    RhinoApp.WriteLine("FreeformBlend: Failed to update parent surface for Auto Trim.");
                    continue;
                }

                if (preservedModes.Count > 0)
                    ApplyAnalysisModes(item.ParentId, preservedModes);

                if (item.TrimmedBySide1 && !side1HasCos && item.RematchCurveSide1 is not null)
                    RematchTrimmedEdgeAndDirection(item.ResultBrep, item.RematchCurveSide1, isSide1: true);
                if (item.TrimmedBySide2 && !side2HasCos && item.RematchCurveSide2 is not null)
                    RematchTrimmedEdgeAndDirection(item.ResultBrep, item.RematchCurveSide2, isSide1: false);

                if (item.ChainRematches is not null)
                {
                    foreach (var (isS1, origEdgeIdx, refCrv) in item.ChainRematches)
                    {
                        var segs = isS1 ? _definition.Side1Segments : _definition.Side2Segments;
                        if (segs.Count == 1)
                            RematchTrimmedEdgeAndDirection(item.ResultBrep, refCrv, isS1);
                        else
                            RematchChainSegmentEdge(segs, item.ParentId, origEdgeIdx, item.ResultBrep, refCrv);
                    }
                }

                if (item.TrimmedBySide1 && side1HasCos && trimmedCosParent1 is null)
                {
                    trimmedCosParent1 = item.ParentId;
                    itemForCos1 = item;
                }
                if (item.TrimmedBySide2 && side2HasCos && trimmedCosParent2 is null)
                {
                    trimmedCosParent2 = item.ParentId;
                    itemForCos2 = item;
                }
            }

            PreTrimParentSnapshot? CreateCosSnapshotFromLiveParent(PendingParentReplacement item)
            {
                var docObj = _doc.Objects.FindId(item.ParentId);
                if (docObj is not null &&
                    RhinoEdgeSampler.TryResolveBrep(docObj.Geometry, out Brep? actualBrep, out bool ownsActual) &&
                    actualBrep is not null)
                {
                    try
                    {
                        return PreTrimParentSnapshot.Create(item.ParentId, item.SourcePreTrimBrep, actualBrep);
                    }
                    finally
                    {
                        if (ownsActual)
                            actualBrep.Dispose();
                    }
                }

                return PreTrimParentSnapshot.Create(item.ParentId, item.SourcePreTrimBrep, item.ResultBrep);
            }

            if (side1HasCos)
            {
                _definition.Side1PreTrim = (_definition.TrimSide1 && itemForCos1 is not null)
                    ? CreateCosSnapshotFromLiveParent(itemForCos1)
                    : null;
            }
            else if (!_definition.TrimSide1)
            {
                _definition.Side1PreTrim = null;
            }

            if (side2HasCos)
            {
                _definition.Side2PreTrim = (_definition.TrimSide2 && itemForCos2 is not null)
                    ? CreateCosSnapshotFromLiveParent(itemForCos2)
                    : null;
            }
            else if (!_definition.TrimSide2)
            {
                _definition.Side2PreTrim = null;
            }

            // Reset parameter shift on trimmed non-COS edge side(s) so saved history matches the newly trimmed boundary edge.
            bool resetP1 = !side1HasCos && expectedSide1 > 0 && succeededSide1 == expectedSide1;
            bool resetP2 = !side2HasCos && expectedSide2 > 0 && succeededSide2 == expectedSide2;
            if (resetP1 || resetP2)
            {
                _definition.Parameters = _definition.Parameters with
                {
                    Side1Parameter = resetP1 ? 0.0 : _definition.Parameters.Side1Parameter,
                    Side2Parameter = resetP2 ? 0.0 : _definition.Parameters.Side2Parameter
                };
            }
        }
        finally
        {
            foreach (var item in plan)
                item.Dispose();
        }
    }

    private List<PendingParentReplacement> ComputePendingParentTrimPlan(
        bool reportWarnings,
        out int expectedSide1,
        out int expectedSide2,
        out int succeededSide1,
        out int succeededSide2)
    {
        expectedSide1 = 0;
        expectedSide2 = 0;
        succeededSide1 = 0;
        succeededSide2 = 0;

        var results = new List<PendingParentReplacement>();
        if (_currentOutput is null)
            return results;

        bool side1HasCos = _definition.Side1Segments.Exists(s => s.IsCurveOnSurface);
        bool side2HasCos = _definition.Side2Segments.Exists(s => s.IsCurveOnSurface);
        bool hasAnyParamShift = _definition.Parameters.ModifyParameter;

        // For non-COS edges, never auto-trim a side whose cross-tangent was flipped 180° into the parent interior.
        // For COS curves, KeepInteriorPoint already tracks -finalOutwardCross so both orientations trim accurately.
        bool allowS1 = _definition.TrimSide1 && (side1HasCos || (hasAnyParamShift && !_definition.Parameters.FlipSide1Tangent));
        bool allowS2 = _definition.TrimSide2 && (side2HasCos || (hasAnyParamShift && !_definition.Parameters.FlipSide2Tangent));

        Surface? autoTrimSrf1 = (allowS1 && hasAnyParamShift && !_definition.Parameters.FlipSide1Tangent) ? _currentOutput.TrimmedParentSurface1 : null;
        Surface? autoTrimSrf2 = (allowS2 && hasAnyParamShift && !_definition.Parameters.FlipSide2Tangent) ? _currentOutput.TrimmedParentSurface2 : null;
        var trims1 = allowS1 ? _currentOutput.Side1ParentTrims : null;
        var trims2 = allowS2 ? _currentOutput.Side2ParentTrims : null;

        bool useFallbackSingle1 = allowS1 && (trims1 is null || trims1.Count == 0 ||
            (_definition.Side1Segments.Count == 1 && trims1.Count == 1 && trims1[0].IsFullUntrimmedBoundary && autoTrimSrf1 is not null));
        bool useFallbackSingle2 = allowS2 && (trims2 is null || trims2.Count == 0 ||
            (_definition.Side2Segments.Count == 1 && trims2.Count == 1 && trims2[0].IsFullUntrimmedBoundary && autoTrimSrf2 is not null));

        var candidateParentIds = new List<Guid>();
        void AddCandidate(Guid id)
        {
            if (id != Guid.Empty && !candidateParentIds.Contains(id))
                candidateParentIds.Add(id);
        }

        if (allowS1)
        {
            if (useFallbackSingle1)
            {
                if (autoTrimSrf1 is not null)
                {
                    AddCandidate(_definition.Side1ObjectId);
                    expectedSide1 = 1;
                }
            }
            else if (trims1 is not null)
            {
                expectedSide1 = trims1.Count;
                foreach (var t in trims1) AddCandidate(t.ObjectId);
            }
        }

        if (allowS2)
        {
            if (useFallbackSingle2)
            {
                if (autoTrimSrf2 is not null)
                {
                    AddCandidate(_definition.Side2ObjectId);
                    expectedSide2 = 1;
                }
            }
            else if (trims2 is not null)
            {
                expectedSide2 = trims2.Count;
                foreach (var t in trims2) AddCandidate(t.ObjectId);
            }
        }

        foreach (Guid preId in _activePreTrimParents.Keys)
            AddCandidate(preId);

        if (candidateParentIds.Count == 0)
            return results;

        double splitTol = System.Math.Max(_doc.ModelAbsoluteTolerance, 1e-4);

        foreach (Guid parentId in candidateParentIds)
        {
            var parentObj = _doc.Objects.FindId(parentId);
            if (parentObj is null)
                continue;

            Brep? sourcePreBrep = null;
            if (_activePreTrimParents.TryGetValue(parentId, out Brep? activePre))
            {
                sourcePreBrep = activePre.DuplicateBrep();
            }
            else if (RhinoEdgeSampler.TryResolveBrep(parentObj.Geometry, out Brep? resolvedDocBrep, out bool ownsDoc) && resolvedDocBrep is not null)
            {
                sourcePreBrep = ownsDoc ? resolvedDocBrep : resolvedDocBrep.DuplicateBrep();
            }

            if (sourcePreBrep is null)
                continue;

            if (sourcePreBrep.Faces.Count > 1)
            {
                if (reportWarnings)
                    RhinoApp.WriteLine("FreeformBlend: Parent is a polysurface; cannot auto-trim polysurface directly.");
                sourcePreBrep.Dispose();
                continue;
            }

            Brep? working = sourcePreBrep.DuplicateBrep();
            Curve? rematchCrv1 = null;
            Curve? rematchCrv2 = null;
            List<(bool IsSide1, int OrigEdgeIndex, Curve ContactCurve)>? chainRematches = null;
            bool trimmedS1 = false;
            bool trimmedS2 = false;

            try
            {
                if (working is null)
                    continue;

                bool sameSharedNonCos = !side1HasCos && !side2HasCos
                    && allowS1 && allowS2
                    && _definition.Side1Segments.Count == 1
                    && _definition.Side2Segments.Count == 1
                    && _definition.Side1ObjectId == parentId
                    && _definition.Side2ObjectId == parentId
                    && (autoTrimSrf1 is not null || autoTrimSrf2 is not null);

                if (sameSharedNonCos)
                {
                    Curve? ref1 = autoTrimSrf1 is not null ? _currentOutput.ShiftedContactCurve1?.DuplicateCurve() : null;
                    Curve? ref2 = autoTrimSrf2 is not null ? _currentOutput.ShiftedContactCurve2?.DuplicateCurve() : null;
                    if (ref1 is null && _definition.Side1EdgeIndex >= 0 && _definition.Side1EdgeIndex < sourcePreBrep.Edges.Count)
                        ref1 = sourcePreBrep.Edges[_definition.Side1EdgeIndex].DuplicateCurve();
                    if (ref2 is null && _definition.Side2EdgeIndex >= 0 && _definition.Side2EdgeIndex < sourcePreBrep.Edges.Count)
                        ref2 = sourcePreBrep.Edges[_definition.Side2EdgeIndex].DuplicateCurve();

                    NurbsSurface? combined = null;
                    try
                    {
                        if (autoTrimSrf1 is not null && autoTrimSrf2 is not null)
                        {
                            combined = TryCombineTwoParentTrims(autoTrimSrf1, autoTrimSrf2);
                            if (combined is null && reportWarnings)
                                RhinoApp.WriteLine("FreeformBlend: Shared parent dual-side trim regions overlapped; parent surface left untrimmed.");
                        }
                        else
                        {
                            combined = (autoTrimSrf1 ?? autoTrimSrf2)?.ToNurbsSurface();
                        }

                        if (combined is not null)
                        {
                            Brep? combinedBrep = combined.ToBrep();
                            if (combinedBrep is not null)
                            {
                                working.Dispose();
                                working = combinedBrep;
                                trimmedS1 = autoTrimSrf1 is not null;
                                trimmedS2 = autoTrimSrf2 is not null;
                                if (trimmedS1) succeededSide1++;
                                if (trimmedS2) succeededSide2++;
                                rematchCrv1 = ref1; ref1 = null;
                                rematchCrv2 = ref2; ref2 = null;
                            }
                        }
                    }
                    finally
                    {
                        combined?.Dispose();
                        ref1?.Dispose();
                        ref2?.Dispose();
                    }
                }
                else
                {
                    if (allowS1)
                    {
                        if (useFallbackSingle1 && _definition.Side1ObjectId == parentId && autoTrimSrf1 is not null)
                        {
                            Brep? trimmed = autoTrimSrf1.ToBrep();
                            if (trimmed is not null)
                            {
                                working.Dispose();
                                working = trimmed;
                                trimmedS1 = true;
                                succeededSide1++;
                                rematchCrv1 = _currentOutput.ShiftedContactCurve1?.DuplicateCurve();
                            }
                        }
                        else if (!useFallbackSingle1 && trims1 is not null)
                        {
                            foreach (var entry in trims1)
                            {
                                if (entry.ObjectId != parentId) continue;
                                Brep? next = null;
                                if (entry.IsFullUntrimmedBoundary && entry.UntrimmedReplacementSurface is not null)
                                    next = entry.UntrimmedReplacementSurface.ToBrep();
                                else if (entry.SegmentContactCurve is not null)
                                    next = TrySplitSingleFaceBrepKeepInterior(working, entry.SegmentContactCurve, entry.KeepInteriorPoint, splitTol);

                                if (next is not null)
                                {
                                    working.Dispose();
                                    working = next;
                                    trimmedS1 = true;
                                    succeededSide1++;
                                    if (!entry.IsCosTrim && entry.SegmentContactCurve is not null)
                                    {
                                        chainRematches ??= new();
                                        chainRematches.Add((true, entry.OriginalEdgeIndex, entry.SegmentContactCurve));
                                    }
                                }
                                else if (reportWarnings)
                                {
                                    RhinoApp.WriteLine("FreeformBlend: Could not split Side 1 parent surface (contact curve did not divide the face into two regions).");
                                }
                            }
                        }
                    }

                    if (allowS2)
                    {
                        if (useFallbackSingle2 && _definition.Side2ObjectId == parentId && autoTrimSrf2 is not null)
                        {
                            Brep? trimmed = autoTrimSrf2.ToBrep();
                            if (trimmed is not null)
                            {
                                working.Dispose();
                                working = trimmed;
                                trimmedS2 = true;
                                succeededSide2++;
                                rematchCrv2 = _currentOutput.ShiftedContactCurve2?.DuplicateCurve();
                            }
                        }
                        else if (!useFallbackSingle2 && trims2 is not null)
                        {
                            foreach (var entry in trims2)
                            {
                                if (entry.ObjectId != parentId) continue;
                                Brep? next = null;
                                if (entry.IsFullUntrimmedBoundary && entry.UntrimmedReplacementSurface is not null)
                                    next = entry.UntrimmedReplacementSurface.ToBrep();
                                else if (entry.SegmentContactCurve is not null)
                                    next = TrySplitSingleFaceBrepKeepInterior(working, entry.SegmentContactCurve, entry.KeepInteriorPoint, splitTol);

                                if (next is not null)
                                {
                                    working.Dispose();
                                    working = next;
                                    trimmedS2 = true;
                                    succeededSide2++;
                                    if (!entry.IsCosTrim && entry.SegmentContactCurve is not null)
                                    {
                                        chainRematches ??= new();
                                        chainRematches.Add((false, entry.OriginalEdgeIndex, entry.SegmentContactCurve));
                                    }
                                }
                                else if (reportWarnings)
                                {
                                    RhinoApp.WriteLine("FreeformBlend: Could not split Side 2 parent surface (contact curve did not divide the face into two regions).");
                                }
                            }
                        }
                    }
                }

                bool isRestored = !trimmedS1 && !trimmedS2 && _activePreTrimParents.ContainsKey(parentId);
                if (trimmedS1 || trimmedS2 || isRestored)
                {
                    results.Add(new PendingParentReplacement
                    {
                        ParentId = parentId,
                        SourcePreTrimBrep = sourcePreBrep,
                        ResultBrep = working,
                        IsRestoredUntrimmed = isRestored,
                        TrimmedBySide1 = trimmedS1,
                        TrimmedBySide2 = trimmedS2,
                        RematchCurveSide1 = rematchCrv1,
                        RematchCurveSide2 = rematchCrv2,
                        ChainRematches = chainRematches
                    });
                    sourcePreBrep = null;
                    working = null;
                    rematchCrv1 = null;
                    rematchCrv2 = null;
                }
            }
            finally
            {
                sourcePreBrep?.Dispose();
                working?.Dispose();
                rematchCrv1?.Dispose();
                rematchCrv2?.Dispose();
            }
        }

        return results;
    }

    private void SyncTrimPreviewObjects()
    {
        if (!_definition.TrimSide1 && !_definition.TrimSide2 &&
            _activePreTrimParents.Count == 0 &&
            _trimPreviewIdsByParent.Count == 0 &&
            _conduit.HiddenTrimParentIds.Count == 0)
        {
            return;
        }

        var desiredPreviews = new Dictionary<Guid, (Brep Brep, bool IsFullPreTrim)>();
        var planToDispose = new List<PendingParentReplacement>();

        try
        {
            if (_isDraggingTrimBoundaryHandle || _currentOutput is null)
            {
                foreach (var kvp in _activePreTrimParents)
                {
                    Brep? dup = kvp.Value.DuplicateBrep();
                    if (dup is not null)
                        desiredPreviews[kvp.Key] = (dup, true);
                }
            }
            else
            {
                planToDispose = ComputePendingParentTrimPlan(reportWarnings: false, out _, out _, out _, out _);
                foreach (var item in planToDispose)
                {
                    Brep? dup = item.ResultBrep.DuplicateBrep();
                    if (dup is not null)
                        desiredPreviews[item.ParentId] = (dup, item.IsRestoredUntrimmed);
                }

                // If a previously-trimmed parent failed to split at a new curve location, keep showing
                // its pre-trim surface so dragging remains visually consistent instead of snapping back.
                foreach (var kvp in _activePreTrimParents)
                {
                    if (!desiredPreviews.ContainsKey(kvp.Key))
                    {
                        Brep? dup = kvp.Value.DuplicateBrep();
                        if (dup is not null)
                            desiredPreviews[kvp.Key] = (dup, true);
                    }
                }
            }

            bool prevUndo = _doc.UndoRecordingEnabled;
            _isMutatingLiveObject = true;
            _doc.UndoRecordingEnabled = false;
            try
            {
                var obsoleteParents = new List<Guid>();
                foreach (Guid parentId in _trimPreviewIdsByParent.Keys)
                {
                    if (!desiredPreviews.ContainsKey(parentId))
                        obsoleteParents.Add(parentId);
                }

                foreach (Guid parentId in obsoleteParents)
                {
                    if (_trimPreviewIdsByParent.TryGetValue(parentId, out Guid prevObjId))
                    {
                        var prevObj = _doc.Objects.FindId(prevObjId);
                        if (prevObj is not null)
                            _doc.Objects.Delete(prevObj, quiet: true, ignoreModes: true);
                        _trimPreviewIdsByParent.Remove(parentId);
                    }
                    _previewShowingPreTrimIds.Remove(parentId);
                    _conduit.HiddenTrimParentIds.Remove(parentId);
                }

                foreach (var (parentId, (previewBrep, isFullPreTrim)) in desiredPreviews)
                {
                    var parentObj = _doc.Objects.FindId(parentId);
                    if (parentObj is null)
                        continue;

                    if (_trimPreviewIdsByParent.TryGetValue(parentId, out Guid existingPreviewId) &&
                        _doc.Objects.FindId(existingPreviewId) is not null)
                    {
                        if (isFullPreTrim && _previewShowingPreTrimIds.Contains(parentId))
                        {
                            _conduit.HiddenTrimParentIds.Add(parentId);
                            continue;
                        }

                        var activeModes = CaptureActiveAnalysisModes(existingPreviewId);
                        using var prevRef = new ObjRef(_doc, existingPreviewId);
                        if (_doc.Objects.Replace(prevRef, previewBrep))
                        {
                            if (activeModes.Count > 0)
                                ApplyAnalysisModes(existingPreviewId, activeModes);
                            if (isFullPreTrim) _previewShowingPreTrimIds.Add(parentId);
                            else _previewShowingPreTrimIds.Remove(parentId);
                            _conduit.HiddenTrimParentIds.Add(parentId);
                            continue;
                        }
                    }

                    var attrs = parentObj.Attributes.Duplicate();
                    attrs.ObjectId = Guid.Empty;
                    attrs.UserDictionary.Clear();
                    attrs.Visible = true;

                    Guid newPreviewId = _doc.Objects.AddBrep(previewBrep, attrs);
                    if (newPreviewId != Guid.Empty)
                    {
                        _trimPreviewIdsByParent[parentId] = newPreviewId;
                        if (isFullPreTrim) _previewShowingPreTrimIds.Add(parentId);
                        else _previewShowingPreTrimIds.Remove(parentId);
                        _conduit.HiddenTrimParentIds.Add(parentId);

                        var parentModes = CaptureActiveAnalysisModes(parentId);
                        if (parentModes.Count > 0)
                            ApplyAnalysisModes(newPreviewId, parentModes);
                    }
                }
            }
            finally
            {
                _doc.UndoRecordingEnabled = prevUndo;
                _isMutatingLiveObject = false;
            }
        }
        finally
        {
            foreach (var item in planToDispose)
                item.Dispose();
            foreach (var kvp in desiredPreviews)
                kvp.Value.Brep.Dispose();
        }
    }

    private void RemoveAllTrimPreviews()
    {
        _previewShowingPreTrimIds.Clear();
        _conduit.HiddenTrimParentIds.Clear();

        if (_trimPreviewIdsByParent.Count == 0)
            return;

        bool prevUndo = _doc.UndoRecordingEnabled;
        _isMutatingLiveObject = true;
        _doc.UndoRecordingEnabled = false;
        try
        {
            foreach (Guid previewId in _trimPreviewIdsByParent.Values)
            {
                var obj = _doc.Objects.FindId(previewId);
                if (obj is not null)
                    _doc.Objects.Delete(obj, quiet: true, ignoreModes: true);
            }
            _trimPreviewIdsByParent.Clear();
        }
        finally
        {
            _doc.UndoRecordingEnabled = prevUndo;
            _isMutatingLiveObject = false;
        }
    }

    private static NurbsSurface? TryCombineTwoParentTrims(Surface trim1, Surface trim2)
    {
        Interval u1 = trim1.Domain(0);
        Interval v1 = trim1.Domain(1);
        Interval u2 = trim2.Domain(0);
        Interval v2 = trim2.Domain(1);

        double uTol = System.Math.Max(System.Math.Max(u1.Length, u2.Length) * 1e-6, 1e-9);
        double vTol = System.Math.Max(System.Math.Max(v1.Length, v2.Length) * 1e-6, 1e-9);

        double uMin = System.Math.Max(u1.T0, u2.T0);
        double uMax = System.Math.Min(u1.T1, u2.T1);
        double vMin = System.Math.Max(v1.T0, v2.T0);
        double vMax = System.Math.Min(v1.T1, v2.T1);

        // Reject overlapping/crossed trims that leave no remaining parent region.
        if (uMax <= uMin + uTol || vMax <= vMin + vTol)
            return null;

        NurbsSurface? work = trim1.ToNurbsSurface();
        if (work is null)
            return null;

        try
        {
            if (!ApplyDomainSplitStep(ref work, direction: 0, param: uMin, keepUpper: true, tol: uTol))
                return null;
            if (!ApplyDomainSplitStep(ref work, direction: 0, param: uMax, keepUpper: false, tol: uTol))
                return null;
            if (!ApplyDomainSplitStep(ref work, direction: 1, param: vMin, keepUpper: true, tol: vTol))
                return null;
            if (!ApplyDomainSplitStep(ref work, direction: 1, param: vMax, keepUpper: false, tol: vTol))
                return null;

            NurbsSurface result = work;
            work = null;
            return result;
        }
        finally
        {
            work?.Dispose();
        }
    }

    private static bool ApplyDomainSplitStep(ref NurbsSurface surface, int direction, double param, bool keepUpper, double tol)
    {
        Interval dom = surface.Domain(direction);
        bool needsSplit = keepUpper ? (param > dom.T0 + tol) : (param < dom.T1 - tol);
        if (!needsSplit)
            return true;

        Surface[]? pieces = surface.Split(direction, param);
        if (pieces is null || pieces.Length < 2)
        {
            if (pieces is not null)
            {
                foreach (var piece in pieces)
                    piece?.Dispose();
            }
            return false;
        }

        Surface? chosen = null;
        foreach (var piece in pieces)
        {
            if (piece is null) continue;
            double mid = piece.Domain(direction).Mid;
            bool isUpper = mid >= param;
            if (chosen is null && isUpper == keepUpper)
                chosen = piece;
            else
                piece.Dispose();
        }

        if (chosen is null)
            return false;

        NurbsSurface? next = chosen as NurbsSurface ?? chosen.ToNurbsSurface();
        if (!ReferenceEquals(next, chosen))
            chosen.Dispose();
        if (next is null)
            return false;

        surface.Dispose();
        surface = next;
        return true;
    }

    private static Brep? TrySplitSingleFaceBrepKeepInterior(
        Brep singleFaceBrep,
        Curve splitCurve,
        Point3d keepInteriorPoint,
        double tol)
    {
        if (singleFaceBrep.Faces.Count != 1)
            return null;

        BrepFace face = singleFaceBrep.Faces[0];
        Brep? splitResult = face.Split(new[] { splitCurve }, tol);
        try
        {
            if (splitResult is null || splitResult.Faces.Count < 2)
            {
                splitResult?.Dispose();
                splitResult = null;

                // If the contact curve stopped inside the face, extend it cleanly along the surface
                // to the face boundaries and retry splitting.
                using Curve? extendedOnSrf = TryExtendCurveOnFaceToBoundary(splitCurve, face);
                if (extendedOnSrf is not null)
                    splitResult = face.Split(new[] { extendedOnSrf }, tol);

                if (splitResult is null || splitResult.Faces.Count < 2)
                {
                    splitResult?.Dispose();
                    splitResult = null;

                    using Curve? pulledExt = TrySmoothExtendAndPullToFace(splitCurve, face, tol);
                    if (pulledExt is not null)
                        splitResult = face.Split(new[] { pulledExt }, tol);
                }
            }

            if (splitResult is null || splitResult.Faces.Count < 2)
                return null;

            int keepIdx = -1;
            double bestDist = double.MaxValue;
            for (int i = 0; i < splitResult.Faces.Count; i++)
            {
                BrepFace f = splitResult.Faces[i];
                if (keepInteriorPoint.IsValid && f.ClosestPoint(keepInteriorPoint, out double u, out double v))
                {
                    var rel = f.IsPointOnFace(u, v);
                    double d = f.PointAt(u, v).DistanceTo(keepInteriorPoint);
                    if (rel == PointFaceRelation.Interior && d <= tol * 10.0)
                    {
                        keepIdx = i;
                        break;
                    }
                    if (d < bestDist)
                    {
                        bestDist = d;
                        keepIdx = i;
                    }
                }
            }

            if (keepIdx < 0)
                return null;

            return splitResult.Faces[keepIdx].DuplicateFace(duplicateMeshes: false);
        }
        finally
        {
            splitResult?.Dispose();
        }
    }

    private static Curve? TryExtendCurveOnFaceToBoundary(Curve curve, BrepFace face)
    {
        Curve? current = curve.DuplicateCurve();
        if (current is null)
            return null;

        try
        {
            double curLen = current.GetLength();
            Curve? extStart = current.ExtendOnSurface(CurveEnd.Start, face);
            if (extStart is not null && extStart.IsValid && extStart.GetLength() > curLen)
            {
                current.Dispose();
                current = extStart;
                curLen = current.GetLength();
            }
            else
            {
                extStart?.Dispose();
            }

            Curve? extEnd = current.ExtendOnSurface(CurveEnd.End, face);
            if (extEnd is not null && extEnd.IsValid && extEnd.GetLength() > curLen)
            {
                current.Dispose();
                current = extEnd;
            }
            else
            {
                extEnd?.Dispose();
            }

            return current;
        }
        catch
        {
            current.Dispose();
            return null;
        }
    }

    private static Curve? TrySmoothExtendAndPullToFace(Curve curve, BrepFace face, double tol)
    {
        BoundingBox bbox = face.GetBoundingBox(false);
        double extLen = bbox.IsValid ? System.Math.Max(bbox.Diagonal.Length * 0.5, 1.0) : 10.0;

        Curve? ext3d = null;
        try
        {
            ext3d = curve.Extend(CurveEnd.Both, extLen, CurveExtensionStyle.Smooth);
            if (ext3d is null || !ext3d.IsValid)
                return null;

            Curve[]? pulled = Curve.PullToBrepFace(ext3d, face, System.Math.Clamp(tol, 1e-4, 0.05));
            if (pulled is null || pulled.Length == 0)
                return null;

            Curve? best = null;
            double bestLen = 0.0;
            for (int i = 0; i < pulled.Length; i++)
            {
                Curve? p = pulled[i];
                if (p is not null && p.IsValid)
                {
                    double len = p.GetLength();
                    if (len > bestLen)
                    {
                        best?.Dispose();
                        best = p;
                        bestLen = len;
                    }
                    else
                    {
                        p.Dispose();
                    }
                }
                else
                {
                    p?.Dispose();
                }
            }
            return best;
        }
        catch
        {
            return null;
        }
        finally
        {
            ext3d?.Dispose();
        }
    }

    private static void RematchChainSegmentEdge(
        List<BoundarySegmentRef> segments,
        Guid objectId,
        int originalEdgeIndex,
        Brep trimmedBrep,
        Curve referenceCurve)
    {
        int bestEdge = -1;
        double bestDist = double.MaxValue;
        for (int e = 0; e < trimmedBrep.Edges.Count; e++)
        {
            var edge = trimmedBrep.Edges[e];
            if (!edge.NormalizedLengthParameter(0.5, out double edgeMidT))
                edgeMidT = edge.Domain.Mid;
            Point3d edgeMidPt = edge.PointAt(edgeMidT);
            if (referenceCurve.ClosestPoint(edgeMidPt, out double refT))
            {
                double d = referenceCurve.PointAt(refT).DistanceTo(edgeMidPt);
                if (d < bestDist)
                {
                    bestDist = d;
                    bestEdge = e;
                }
            }
        }

        if (bestEdge < 0)
            return;

        for (int i = 0; i < segments.Count; i++)
        {
            if (segments[i].ObjectId == objectId && segments[i].EdgeIndex == originalEdgeIndex)
            {
                segments[i] = segments[i] with { EdgeIndex = bestEdge, FaceIndex = 0 };
                break;
            }
        }
    }

    private void RematchTrimmedEdgeAndDirection(Brep trimmedBrep, Curve referenceUnflippedCurve, bool isSide1)
    {
        int bestEdge = -1;
        double bestDist = double.MaxValue;
        double bestEdgeMidT = 0.0;
        double bestRefT = 0.0;

        for (int e = 0; e < trimmedBrep.Edges.Count; e++)
        {
            var edge = trimmedBrep.Edges[e];
            if (!edge.NormalizedLengthParameter(0.5, out double edgeMidT))
                edgeMidT = edge.Domain.Mid;

            Point3d edgeMidPt = edge.PointAt(edgeMidT);
            if (referenceUnflippedCurve.ClosestPoint(edgeMidPt, out double refT))
            {
                double d = referenceUnflippedCurve.PointAt(refT).DistanceTo(edgeMidPt);
                if (d < bestDist)
                {
                    bestDist = d;
                    bestEdge = e;
                    bestEdgeMidT = edgeMidT;
                    bestRefT = refT;
                }
            }
        }

        if (bestEdge < 0)
            return;

        Vector3d newEdgeTan = trimmedBrep.Edges[bestEdge].TangentAt(bestEdgeMidT);
        Vector3d refTan = referenceUnflippedCurve.TangentAt(bestRefT);
        bool reversed = newEdgeTan.Unitize() && refTan.Unitize() && Vector3d.Multiply(newEdgeTan, refTan) < 0.0;

        if (isSide1)
        {
            _definition.Side1EdgeIndex = bestEdge;
            _definition.Side1FaceIndex = 0;
            if (reversed)
            {
                _definition.Parameters = _definition.Parameters with
                {
                    FlipSide1Direction = !_definition.Parameters.FlipSide1Direction
                };
            }
        }
        else
        {
            _definition.Side2EdgeIndex = bestEdge;
            _definition.Side2FaceIndex = 0;
            if (reversed)
            {
                _definition.Parameters = _definition.Parameters with
                {
                    FlipSide2Direction = !_definition.Parameters.FlipSide2Direction
                };
            }
        }
    }

    private void CancelAndClose()
    {
        if (_closed) return;
        Cleanup();
        _dialog.Close();
    }

    private bool SyncLiveDocumentObject(Brep brep)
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
                bool replaced = _doc.Objects.Replace(liveRef, brep);
                if (replaced)
                {
                    if (activeModes.Count > 0)
                        ApplyAnalysisModes(_livePreviewId, activeModes);
                    return true;
                }
            }

            // Create a dedicated temporary preview object (never touching _existingBlendId outside a real Undo record!).
            ObjectAttributes attrs;
            if (_existingBlendId != Guid.Empty && _doc.Objects.FindId(_existingBlendId) is { } origObj)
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

            Guid newId = _doc.Objects.AddBrep(brep, attrs);
            if (newId == Guid.Empty)
                return false;

            _livePreviewId = newId;

            // Inherit active visual analysis modes (Zebra, EMap, CurvatureAnalysis) from original blend or parent surfaces.
            if (_existingBlendId != Guid.Empty)
            {
                var origModes = CaptureActiveAnalysisModes(_existingBlendId);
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

        foreach (var seg in _definition.Side1Segments)
            CollectFrom(seg.ObjectId);
        foreach (var seg in _definition.Side2Segments)
            CollectFrom(seg.ObjectId);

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
                // so Rhino's document Undo stack remains 100% intact for unlimited Ctrl+Z!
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

    private IReadOnlyCollection<Guid> GetExcludedOsnapObjectIds()
    {
        if (_trimPreviewIdsByParent.Count == 0)
        {
            if (_livePreviewId != Guid.Empty && _existingBlendId != Guid.Empty)
                return [_livePreviewId, _existingBlendId];
            if (_livePreviewId != Guid.Empty)
                return [_livePreviewId];
            if (_existingBlendId != Guid.Empty)
                return [_existingBlendId];
            return Array.Empty<Guid>();
        }

        var ids = new List<Guid>(2 + _trimPreviewIdsByParent.Count);
        if (_livePreviewId != Guid.Empty) ids.Add(_livePreviewId);
        if (_existingBlendId != Guid.Empty) ids.Add(_existingBlendId);
        foreach (Guid tid in _trimPreviewIdsByParent.Values)
        {
            if (tid != Guid.Empty) ids.Add(tid);
        }
        return ids;
    }

    private void Cleanup()
    {
        if (_closed) return;
        _closed = true;

        FreeformBlendPlugin.Instance?.SaveExplicitPreference(_definition.Parameters.ExplicitControl);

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
        _mouseCallback.Dispose();
        _conduit.Enabled = false;
        _conduit.Output = null;
        _conduit.ActiveOsnapHit = null;
        _conduit.HasLiveDocumentObject = false;
        _conduit.IsDraggingWireframe = false;
        _conduit.HiddenOriginalBlendId = Guid.Empty;
        _conduit.HiddenTrimParentIds.Clear();
        _conduit.Dispose();

        RemoveTemporaryLivePreview();
        RemoveAllTrimPreviews();

        foreach (var b in _activePreTrimParents.Values)
            b.Dispose();
        _activePreTrimParents.Clear();

        _boundaryCache.Dispose();

        _currentOutput?.Dispose();
        _currentOutput = null;

        ActiveSessionManager.Unregister(this);
        if (ReferenceEquals(_activeSession, this))
            _activeSession = null;

        _doc.Views.Redraw();
    }

    public void Dispose() => Cleanup();
}
