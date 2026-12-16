using CADability;
using CADability.Attribute;
using CADability.GeoObject;
using CADability.UserInterface;
using System.Collections.Generic;

namespace ShapeIt
{
    // The permanent entries, which are shown above the entries of the selection:
    // - "insert last operands": a subtraction removes the subtracted solid from the model, here it can be brought back,
    //   as long as there are such solids
    // - "show hidden objects": as long as there are hidden objects in the model
    internal partial class ModellingPropertyEntries
    {
        private const int MaxLastOperands = 10;

        private readonly List<Solid> lastOperands = new List<Solid>(); // copies of the solids subtracted last, the latest first
        private SelectEntry? lastOperandsEntry;

        /// <summary>
        /// The entry with the solids subtracted last. It is the topmost entry of the property page, independent of the
        /// selection, but only shown when there are such solids. Therefore it is not contained in
        /// <see cref="subEntries"/>. It is closed whenever the entries are composed (see <see cref="ShowEntries"/>).
        /// </summary>
        private SelectEntry LastOperandsEntry
        {
            get
            {
                if (lastOperandsEntry == null)
                {
                    lastOperandsEntry = new SelectEntry("MenuId.LastOperands", true);
                    lastOperandsEntry.Targets = SelectionTargets.None; // "delete", "move" etc. must not apply to the selected objects
                }
                return lastOperandsEntry;
            }
        }

        /// <summary>
        /// Must be called when <paramref name="operands"/> have been subtracted from other solids and thereby have been removed
        /// from the model. Copies are kept: undoing the subtraction brings the original solids back into the model, where they
        /// may be modified.
        /// </summary>
        internal void RememberOperands(params Solid[] operands)
        {
            foreach (Solid operand in operands) lastOperands.Insert(0, (Solid)operand.Clone());
            if (lastOperands.Count > MaxLastOperands) lastOperands.RemoveRange(MaxLastOperands, lastOperands.Count - MaxLastOperands);
            UpdateLastOperandsEntry();
        }

        /// <summary>
        /// Forgets the operands, e.g. because they belong to a project that has been closed.
        /// </summary>
        private void ForgetOperands()
        {
            if (lastOperands.Count == 0) return;
            lastOperands.Clear();
            UpdateLastOperandsEntry();
        }

        private void UpdateLastOperandsEntry()
        {
            LastOperandsEntry.RemoveAll();
            foreach (Solid operand in lastOperands) LastOperandsEntry.Add(GetLastOperandEntry(operand));
            if (propertyPage != null) ShowEntries(propertyPage); // otherwise another action is running, the entry is shown afterwards
        }

        private DirectMenuEntry GetLastOperandEntry(Solid operand)
        {
            DirectMenuEntry entry = new DirectMenuEntry("MenuId.LastOperands.Solid");
            entry.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected) feedback.ShadowFaces.Add(operand);
                feedback.Refresh();
                return true;
            };
            entry.ExecuteMenu = (frame) =>
            {
                lastOperands.Remove(operand); // it is part of the model now
                cadFrame.Project.GetActiveModel().Add(operand);
                UpdateLastOperandsEntry();
                Clear();
                ComposeModellingEntries(new GeoObjectList(operand), cadFrame.ActiveView, null, false, false); // select the inserted solid
                return true;
            };
            return entry;
        }

        private const string HiddenLayerName = "CADability.Hidden"; // hidden objects are on this layer
        private const string OriginalLayerKey = "CADability.OriginalLayer"; // the user data of a hidden object with its original layer

        private DirectMenuEntry? showHiddenEntry;
        private bool showHiddenEntryVisible; // updated by UpdatePermanentEntries

        /// <summary>
        /// The entries shown above the entries of the selection, from top to bottom.
        /// </summary>
        private IEnumerable<IPropertyEntry> PermanentEntries
        {
            get
            {
                if (lastOperands.Count > 0) yield return LastOperandsEntry; // without operands there would be nothing to open
                if (showHiddenEntryVisible) yield return ShowHiddenEntry;
            }
        }

        private DirectMenuEntry ShowHiddenEntry
        {
            get
            {
                if (showHiddenEntry == null)
                {
                    showHiddenEntry = new DirectMenuEntry("MenuId.ShowHidden");
                    showHiddenEntry.ExecuteMenu = (frame) =>
                    {
                        ShowHiddenObjects();
                        Clear();
                        return true;
                    };
                    showHiddenEntry.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected)
                        {
                            foreach (IGeoObject go in HiddenObjects())
                            {
                                if (go.UserData.ContainsData(OriginalLayerKey)) feedback.ShadowFaces.Add(go);
                            }
                        }
                        feedback.Refresh();
                        return true;
                    };
                }
                return showHiddenEntry;
            }
        }

        private List<IGeoObject> HiddenObjects()
        {
            List<IGeoObject> res = new List<IGeoObject>();
            Model? model = cadFrame.Project?.GetActiveModel();
            // this is called for each removed object, don't iterate over a big model when nothing has ever been hidden
            if (model == null || cadFrame.Project!.LayerList.Find(HiddenLayerName) == null) return res;
            foreach (IGeoObject go in model.AllObjects)
            {
                if (go.Layer != null && go.Layer.Name == HiddenLayerName) res.Add(go);
            }
            return res;
        }

        /// <summary>
        /// Puts the hidden objects back to their original layer.
        /// </summary>
        private void ShowHiddenObjects()
        {
            foreach (IGeoObject go in HiddenObjects())
            {   // restore the original layer and remove the reference to it in the user data
                Layer? layer;
                if (go.UserData.ContainsData(OriginalLayerKey)) layer = go.UserData.GetData(OriginalLayerKey) as Layer;
                else layer = cadFrame.Project.StyleList.GetDefault(Style.EDefaultFor.Solids)?.Layer;
                go.Layer = layer ?? cadFrame.Project.LayerList.Current;
                go.UserData.Remove(OriginalLayerKey);
            }
        }

        /// <summary>
        /// Prepares the permanent entries for being shown: the last operands are closed, "show hidden objects" is only
        /// shown when there are hidden objects.
        /// </summary>
        private void UpdatePermanentEntries()
        {
            if (LastOperandsEntry.IsOpen) LastOperandsEntry.IsOpen = false;
            showHiddenEntryVisible = HiddenObjects().Count > 0;
        }

        /// <summary>
        /// Must be called when objects may have been hidden or shown without composing the entries anew, e.g. by undo.
        /// </summary>
        private void HiddenObjectsChanged()
        {
            if (propertyPage != null && showHiddenEntryVisible != HiddenObjects().Count > 0) ShowEntries(propertyPage);
        }
    }
}
