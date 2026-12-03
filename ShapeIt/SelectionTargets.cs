using CADability;
using CADability.GeoObject;
using System.Collections.Generic;
using System.Linq;

namespace ShapeIt
{
    /// <summary>
    /// The objects a general modification (move, rotate, scale, reflect, align, delete, copy) applies to,
    /// when a certain entry of the modelling property page has the focus. Each first level entry of the
    /// modelling property page declares its targets when it is composed (see <see cref="SelectEntry.Targets"/>),
    /// so that toolbar, main menu, keyboard and mouse dragging all use the same objects.
    /// </summary>
    internal sealed class SelectionTargets
    {
        /// <summary>
        /// Objects which may be modified as a whole: they reside directly in the model.
        /// Empty, when the focused entry describes a part of another object (an edge, a face of a shell).
        /// </summary>
        public GeoObjectList Modify { get; }
        /// <summary>
        /// Objects which may be copied (clipboard). These may be parts of other objects (e.g. faces of a shell, the curves of edges)
        /// or objects which are not in the model at all (e.g. a solid made from a feature).
        /// </summary>
        public GeoObjectList Copy { get; }
        /// <summary>
        /// When <see cref="Modify"/> is empty: dragging these objects with the mouse creates copies of <see cref="Copy"/>
        /// (e.g. a face or a feature), instead of doing nothing.
        /// </summary>
        public bool DragCopies { get; }
        /// <summary>
        /// The entry handles the delete key itself (e.g. a face of a solid, which asks the user before it destroys the solid),
        /// so "Delete" is available, although <see cref="Modify"/> is empty.
        /// </summary>
        public bool EntryDeletes { get; }
        /// <summary>True, when the "Delete" command can do something with these targets.</summary>
        public bool CanDelete => Modify.Count > 0 || EntryDeletes;

        public SelectionTargets(IEnumerable<IGeoObject> modify, IEnumerable<IGeoObject> copy, bool dragCopies = false, bool entryDeletes = false)
        {
            Modify = new GeoObjectList(modify);
            Copy = new GeoObjectList(copy);
            DragCopies = dragCopies;
            EntryDeletes = entryDeletes;
            System.Diagnostics.Debug.Assert(Modify.All(IsFreeModelObject));
        }

        /// <summary>No objects at all: the focused entry declares, that nothing may be modified or copied.</summary>
        public static SelectionTargets None { get; } = new SelectionTargets(new IGeoObject[0], new IGeoObject[0]);

        /// <summary>
        /// Targets for the provided objects: they may be modified, if they all reside directly in the model,
        /// otherwise they may only be copied.
        /// </summary>
        public static SelectionTargets For(IEnumerable<IGeoObject> objects, bool dragCopies = false, bool entryDeletes = false)
        {
            List<IGeoObject> list = objects.Where(go => go != null).ToList();
            if (list.Count > 0 && list.All(IsFreeModelObject)) return new SelectionTargets(list, list, false, entryDeletes);
            return new SelectionTargets(new IGeoObject[0], list, dragCopies, entryDeletes);
        }

        /// <summary>
        /// True, when <paramref name="go"/> may be moved, rotated, scaled, reflected or deleted as a whole:
        /// only objects that reside directly in a model. The curve of an edge (owner is the edge), a face of a shell
        /// or any other part of a composed object must never be modified this way, because it would break its owner.
        /// </summary>
        public static bool IsFreeModelObject(IGeoObject go) => go != null && go.Owner is Model;
    }
}
