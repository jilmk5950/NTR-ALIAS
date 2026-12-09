using System;
using System.Collections.Generic;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Common contract implemented by modeless interactive Rhino tool sessions
/// (e.g., Freeform Blend, Freeform Curve Blend, Align) so mutual exclusion,
/// live-object mutation suppression, and parent-change notifications are handled uniformly.
/// </summary>
public interface IInteractiveToolSession
{
    /// <summary>Runtime serial number of the Rhino document this session operates on.</summary>
    uint DocumentRuntimeSerialNumber { get; }

    /// <summary>
    /// True while the session is adding, replacing, or deleting its temporary live preview object
    /// so document event watchers ignore self-induced mutations.
    /// </summary>
    bool IsMutatingLiveObject { get; }

    /// <summary>
    /// Object ID of the existing committed Rhino object currently being edited (Query Edit / In-Place),
    /// or <see cref="Guid.Empty"/> when creating a brand-new object or while committing.
    /// </summary>
    Guid ActiveEditedObjectId { get; }

    /// <summary>Cancels the interactive session cleanly, restoring the document and closing its UI.</summary>
    void CancelAndClose();

    /// <summary>Notifies the session that one or more scene objects were modified so it can refresh if needed.</summary>
    void NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds);
}

/// <summary>
/// Lightweight static coordinator enforcing mutual exclusion across all modeless tool sessions
/// and exposing unified live-mutation and active-edit queries to history managers.
/// </summary>
public static class ActiveSessionManager
{
    private static IInteractiveToolSession? _activeSession;

    /// <summary>Currently active modeless interactive tool session, if any.</summary>
    public static IInteractiveToolSession? ActiveSession => _activeSession;

    /// <summary>True when the active tool session is mutating its temporary live preview object.</summary>
    public static bool IsAnySessionMutatingLiveObject =>
        _activeSession is { IsMutatingLiveObject: true };

    /// <summary>Object ID currently under active interactive edit, or <see cref="Guid.Empty"/>.</summary>
    public static Guid ActiveEditedObjectId =>
        _activeSession?.ActiveEditedObjectId ?? Guid.Empty;

    /// <summary>
    /// Registers a new active session, cleanly cancelling any previously active session first.
    /// </summary>
    public static void RegisterActive(IInteractiveToolSession session)
    {
        ArgumentNullException.ThrowIfNull(session);

        var previous = _activeSession;
        if (previous is not null && !ReferenceEquals(previous, session))
        {
            _activeSession = null;
            previous.CancelAndClose();
        }

        _activeSession = session;
    }

    /// <summary>Unregisters the given session if it is currently the active session.</summary>
    public static void Unregister(IInteractiveToolSession session)
    {
        if (ReferenceEquals(_activeSession, session))
            _activeSession = null;
    }

    /// <summary>Cancels and closes whichever modeless tool session is currently active.</summary>
    public static void CancelActiveSession()
    {
        var current = _activeSession;
        if (current is null)
            return;

        _activeSession = null;
        current.CancelAndClose();
    }

    /// <summary>Forwards parent object change notifications to the active session when documents match.</summary>
    public static void NotifyParentsChanged(uint docSerial, IReadOnlyCollection<Guid> changedIds)
    {
        var current = _activeSession;
        if (current is null || current.DocumentRuntimeSerialNumber != docSerial || changedIds.Count == 0)
            return;

        current.NotifyParentsChanged(docSerial, changedIds);
    }
}
