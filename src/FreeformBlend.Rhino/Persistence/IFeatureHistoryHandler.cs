using System;
using System.Collections.Generic;
using Rhino;
using Rhino.DocObjects;

namespace FreeformBlend.Rhino.Persistence;

/// <summary>
/// Extensible feature-history handler contract consumed by <see cref="BlendHistoryManager"/>.
/// Allows surfacing commands (Freeform Blend, Curve Blend, Align, Flange, Fillet, Sweep) to plug into
/// always-on parent tracking, cascaded updates, and Rhino <c>_HistoryPurge</c> metadata cleanup
/// via a single <see cref="BlendHistoryManager.RegisterHandler"/> call.
/// </summary>
public interface IFeatureHistoryHandler
{
    /// <summary>Unique <see cref="Rhino.Collections.ArchivableDictionary"/> key stored in ObjectAttributes.UserDictionary.</summary>
    string DictionaryKey { get; }

    /// <summary>Rhino object types scanned for this feature (default: Brep, Surface, Curve).</summary>
    ObjectType ObjectTypeFilter => ObjectType.Brep | ObjectType.Surface | ObjectType.Curve;

    /// <summary>Returns true if <paramref name="obj"/> carries valid persisted metadata for this feature.</summary>
    bool HandlesObject(RhinoObject obj);

    /// <summary>Returns true if <paramref name="obj"/> was committed with a native Rhino <see cref="HistoryRecord"/>.</summary>
    bool UsesNativeHistory(RhinoObject obj) => false;

    /// <summary>
    /// Returns true if a non-native-history object (e.g. In-Place Align) has been directly modified
    /// outside the plugin so its construction history is broken.
    /// </summary>
    bool HasBrokenNonNativeHistory(RhinoObject obj) => false;

    /// <summary>
    /// Returns true if automatic history updates are enabled for <paramref name="obj"/>
    /// (including duplicate/owner-ID and native-history-purge checks).
    /// </summary>
    bool IsAutoUpdateEnabled(RhinoObject obj) => HandlesObject(obj);

    /// <summary>Extracts all distinct parent object IDs referenced by <paramref name="obj"/>.</summary>
    bool TryGetParentIds(RhinoObject obj, out IReadOnlyList<Guid> parentIds);

    /// <summary>
    /// Re-solves and updates <paramref name="childObj"/> in <paramref name="doc"/> in response to
    /// changes in <paramref name="changedParentIds"/>. Called inside <see cref="BlendHistoryManager"/>'s
    /// active Undo record and re-entrancy guard. Returns true if the document object was replaced.
    /// </summary>
    bool TryUpdateForParentChange(RhinoDoc doc, RhinoObject childObj, HashSet<Guid> changedParentIds);

    /// <summary>
    /// Optional hook for In-Place constrained features (Surface Align, Curve Align, Symmetry Align):
    /// when the aligned object itself is directly modified by Rhino (Move/Gumball, PointsOn, Rebuild,
    /// ChangeDegree), absorbs the edited geometry as its new base snapshot and immediately re-solves
    /// alignment against its master or symmetry plane. Returns true if the document object was updated.
    /// </summary>
    bool TryUpdateForSelfEdit(RhinoDoc doc, RhinoObject obj) => false;

    /// <summary>Removes this feature's persisted metadata from <paramref name="obj"/> (called on <c>_HistoryPurge</c>).</summary>
    void PurgeMetadata(RhinoDoc doc, RhinoObject obj);
}
