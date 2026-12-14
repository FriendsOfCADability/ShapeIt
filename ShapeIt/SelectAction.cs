using CADability;
using CADability.GeoObject;
using CADability.Substitutes;

namespace ShapeIt
{
    /// <summary>
    /// The bottom action of the action stack in ShapeIt. It replaces CADability's <see cref="CADability.Actions.SelectObjectsAction"/>,
    /// which is never used in ShapeIt: the selection and all modelling operations of the selected objects are implemented by
    /// <see cref="ModellingPropertyEntries"/>, which receives the mouse input of this action. Other actions (constructions,
    /// modifications) are set on top of this action and return to it, when they are finished.
    /// </summary>
    /// <remarks>
    /// CADability sets a <see cref="CADability.Actions.SelectObjectsAction"/> when a project is opened and the action stack is empty.
    /// <see cref="ModellingPropertyEntries"/> sets this action in its ProjectOpenedEvent handler (where the stack is empty), so CADability
    /// doesn't create its own select action. At startup the project already exists, there the select action of CADability is replaced.
    /// </remarks>
    internal class SelectAction : CADability.Actions.Action, CADability.Actions.ISelectionAction
    {
        /// <summary>
        /// The kind of mouse message forwarded to <see cref="ModellingPropertyEntries"/>.
        /// </summary>
        internal enum MouseAction { MouseDown, MouseMove, MouseUp }

        private readonly ModellingPropertyEntries modelling;

        /// <summary>
        /// The entries, which show the selection and its modelling operations and receive the mouse input of this action.
        /// </summary>
        internal ModellingPropertyEntries Modelling => modelling;

        public SelectAction(ModellingPropertyEntries modelling)
        {
            this.modelling = modelling;
            ChangeTabInControlCenter = false; // the bottom action never switches the property page
            AutoCursor = false; // the cursor is set by ModellingPropertyEntries
            ViewType = typeof(ModelView); // like the SelectObjectsAction: only views with a model
        }

        /// <summary>
        /// The same id as CADability's SelectObjectsAction: CADability uses it to recognize the bottom action
        /// (e.g. "MenuId.Select" aborts any action but this one).
        /// </summary>
        public override string GetID() => "SelectObjects";

        /// <summary>
        /// The SelectAction has been set or an action on top of it has been removed: the modelling entries are shown on the page "Action".
        /// </summary>
        public override void OnActivate(CADability.Actions.Action OldActiveAction, bool SettingAction)
        {
            base.OnActivate(OldActiveAction, SettingAction);
            modelling.ShowOnActionPage(OldActiveAction);
        }
        /// <summary>
        /// Another action is set on top of this action (it shows its input on the page "Action") or this action is removed (project closed).
        /// </summary>
        public override void OnInactivate(CADability.Actions.Action NewActiveAction, bool RemovingAction)
        {
            modelling.HideFromActionPage(NewActiveAction);
            base.OnInactivate(NewActiveAction, RemovingAction);
        }

        public override void OnMouseDown(MouseEventArgs e, IView vw)
        {
            modelling.ProcessMouse(MouseAction.MouseDown, e, vw);
        }
        public override void OnMouseMove(MouseEventArgs e, IView vw)
        {
            modelling.ProcessMouse(MouseAction.MouseMove, e, vw);
        }
        public override void OnMouseUp(MouseEventArgs e, IView vw)
        {
            modelling.ProcessMouse(MouseAction.MouseUp, e, vw);
        }
        public override bool OnEscape()
        {
            return modelling.OnEscape();
        }
        public override bool OnDelete()
        {
            return modelling.OnDeleteKey();
        }

        // ISelectionAction: CADability tests for this interface instead of its SelectObjectsAction, e.g. when an object
        // is exploded via its context menu and the resulting parts are to be selected.

        /// <summary>
        /// The objects which general modifications apply to (see <see cref="ModellingPropertyEntries.SelectedObjects"/>).
        /// </summary>
        public GeoObjectList GetSelectedObjects() => modelling.SelectedObjects;
        public void SetSelectedObjects(GeoObjectList selObj) => modelling.SetSelection(selObj);
        public void AddSelectedObject(IGeoObject selObj)
        {
            GeoObjectList newSelection = new GeoObjectList(modelling.CurrentSelection);
            if (!newSelection.Contains(selObj)) newSelection.Add(selObj);
            modelling.SetSelection(newSelection);
        }
        public void RemoveSelectedObject(IGeoObject toDeselect)
        {
            GeoObjectList newSelection = new GeoObjectList(modelling.CurrentSelection);
            newSelection.Remove(toDeselect);
            modelling.SetSelection(newSelection);
        }
        public void ClearSelectedObjects() => modelling.ClearSelection();

        /// <summary>
        /// Makes sure, that a <see cref="SelectAction"/> is the bottom action of the action stack of <paramref name="frame"/>:
        /// replaces CADability's SelectObjectsAction, if it is there, or sets a new SelectAction on an empty stack.
        /// Does nothing while another action is running.
        /// </summary>
        internal static void Install(IFrame frame, ModellingPropertyEntries modelling)
        {
            if (frame.ActiveAction is SelectAction) return;
            if (frame.ActiveAction is CADability.Actions.SelectObjectsAction)
            {   // the SelectObjectsAction is always the bottom action, i.e. the only one on the stack
                frame.RemoveActiveAction();
            }
            if (frame.ActiveAction == null) frame.SetAction(new SelectAction(modelling));
        }
    }
}
