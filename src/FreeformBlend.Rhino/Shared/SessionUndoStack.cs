using System;
using System.Collections.Generic;

namespace FreeformBlend.Rhino.Shared;

/// <summary>
/// Generic bounded in-session Undo/Redo snapshot ring for interactive modeless tool sessions.
/// Stores immutable or cloned parameter snapshots with deduplication of consecutive identical states.
/// </summary>
public sealed class SessionUndoStack<TSnapshot>
{
    public const int DefaultMaxEntries = 64;

    private readonly List<TSnapshot> _entries = new();
    private readonly int _maxEntries;
    private readonly IEqualityComparer<TSnapshot> _comparer;
    private readonly Func<TSnapshot, TSnapshot> _cloner;
    private int _currentIndex = -1;

    public SessionUndoStack(
        int maxEntries = DefaultMaxEntries,
        IEqualityComparer<TSnapshot>? comparer = null,
        Func<TSnapshot, TSnapshot>? cloner = null)
    {
        _maxEntries = System.Math.Max(2, maxEntries);
        _comparer = comparer ?? EqualityComparer<TSnapshot>.Default;
        _cloner = cloner ?? (static s => s);
    }

    public int Count => _entries.Count;
    public int CurrentIndex => _currentIndex;
    public bool CanUndo => _currentIndex > 0;
    public bool CanRedo => _currentIndex >= 0 && _currentIndex < _entries.Count - 1;

    public bool TryGetCurrent(out TSnapshot snapshot)
    {
        if (_currentIndex >= 0 && _currentIndex < _entries.Count)
        {
            snapshot = _cloner(_entries[_currentIndex]);
            return true;
        }

        snapshot = default!;
        return false;
    }

    /// <summary>
    /// Pushes a new snapshot onto the ring if it differs from the current entry, discarding any redo tail.
    /// Returns true if a new entry was recorded.
    /// </summary>
    public bool Push(TSnapshot snapshot)
    {
        TSnapshot cloned = _cloner(snapshot);
        if (_currentIndex >= 0 && _currentIndex < _entries.Count &&
            _comparer.Equals(_entries[_currentIndex], cloned))
        {
            return false;
        }

        if (_currentIndex + 1 < _entries.Count)
            _entries.RemoveRange(_currentIndex + 1, _entries.Count - (_currentIndex + 1));

        _entries.Add(cloned);
        if (_entries.Count > _maxEntries)
            _entries.RemoveAt(0);

        _currentIndex = _entries.Count - 1;
        return true;
    }

    /// <summary>Steps one entry backward and outputs a cloned snapshot.</summary>
    public bool TryUndo(out TSnapshot snapshot)
    {
        if (!CanUndo)
        {
            snapshot = default!;
            return false;
        }

        _currentIndex--;
        snapshot = _cloner(_entries[_currentIndex]);
        return true;
    }

    /// <summary>Steps one entry forward and outputs a cloned snapshot.</summary>
    public bool TryRedo(out TSnapshot snapshot)
    {
        if (!CanRedo)
        {
            snapshot = default!;
            return false;
        }

        _currentIndex++;
        snapshot = _cloner(_entries[_currentIndex]);
        return true;
    }

    /// <summary>Steps one entry backward and returns a cloned snapshot, or throws if <see cref="CanUndo"/> is false.</summary>
    public TSnapshot Undo()
    {
        if (!TryUndo(out var snapshot))
            throw new InvalidOperationException("No undo snapshot available.");
        return snapshot;
    }

    /// <summary>Steps one entry forward and returns a cloned snapshot, or throws if <see cref="CanRedo"/> is false.</summary>
    public TSnapshot Redo()
    {
        if (!TryRedo(out var snapshot))
            throw new InvalidOperationException("No redo snapshot available.");
        return snapshot;
    }

    /// <summary>Clears all recorded snapshots.</summary>
    public void Clear()
    {
        _entries.Clear();
        _currentIndex = -1;
    }

    /// <summary>Clears history and seeds the stack with a single initial snapshot.</summary>
    public void Reset(TSnapshot initialSnapshot)
    {
        Clear();
        Push(initialSnapshot);
    }
}
