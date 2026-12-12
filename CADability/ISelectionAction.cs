using CADability.GeoObject;

namespace CADability.Actions
{
    /// <summary>
    /// The selection of the bottom action of the action stack. CADability's <see cref="SelectObjectsAction"/> implements it,
    /// but an application may replace that action by its own select action. Code which needs the current selection, or which
    /// wants to select the objects it has just created (e.g. "Explode" in the context menu of an object), must test for this
    /// interface instead of the concrete <see cref="SelectObjectsAction"/>.
    /// </summary>
    public interface ISelectionAction
    {
        /// <summary>
        /// Returns the currently selected objects.
        /// </summary>
        GeoObjectList GetSelectedObjects();
        /// <summary>
        /// Replaces the selection by the provided objects.
        /// </summary>
        /// <param name="selObj">The objects to select</param>
        void SetSelectedObjects(GeoObjectList selObj);
        /// <summary>
        /// Adds the provided object to the selection.
        /// </summary>
        /// <param name="selObj">The object to add</param>
        void AddSelectedObject(IGeoObject selObj);
        /// <summary>
        /// Removes the provided object from the selection.
        /// </summary>
        /// <param name="toDeselect">The object to remove</param>
        void RemoveSelectedObject(IGeoObject toDeselect);
        /// <summary>
        /// Clears the selection: no objects are selected after this call.
        /// </summary>
        void ClearSelectedObjects();
    }
}
