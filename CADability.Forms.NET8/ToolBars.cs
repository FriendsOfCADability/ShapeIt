using CADability.UserInterface;
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Security.Policy;
using System.Text;
using System.Windows.Forms;
using System.Xml;

namespace CADability.Forms.NET8
{
    class ToolBars
    {
        /// <summary>
        /// The Tag of a ToolStripSplitButton or ToolStripButton. Used to handle the clicks on this button
        /// </summary>
        private class TagInfo : ICommandHandler
        {
            private readonly string menuId;
            private readonly bool showLastSubMenu; // if true: in a popup menu change the button image to the last executed command of this menu
            private string lastSubMenuId; // the MenuId of the last executed command of this popup menu
            private readonly ICommandHandler commandHandler;
            private readonly ToolStripItem parent;
            public TagInfo(string menuId, ICommandHandler commandHandler, ToolStripItem parent, bool showLastSubMenu = false)
            {
                this.menuId = menuId;
                this.showLastSubMenu = showLastSubMenu;
                lastSubMenuId = "";
                this.commandHandler = commandHandler;
                this.parent = parent;
            }
            bool ICommandHandler.OnCommand(string MenuId)
            {   // ToolStripSplitButton create a popup menu, which is directed to this tag.
                // The ToolStripSplitButton contains the icon of the last selected menu item of the sub menu,
                // which will be used, when the button (and not the drop down part) of the ToolStripSplitButton is clicked.
                if (showLastSubMenu)
                {
                    lastSubMenuId = MenuId;
                    if (parent.GetCurrentParent() is ToolStrip ts)
                    {
                        Bitmap? bmp = SvgBitmapHelper.CreateBitmapFromEmbeddedSvg(MenuId, ts, ts.ImageScalingSize, null);
                        if (bmp != null) parent.Image = bmp;
                    }
                }
                return commandHandler.OnCommand(MenuId);
            }
            bool ICommandHandler.OnUpdateCommand(string MenuId, CommandState CommandState)
            {
                return commandHandler.OnUpdateCommand(MenuId, CommandState);
            }
            void ICommandHandler.OnSelected(MenuWithHandler selectedMenuItem, bool selected) { }
            internal void UpdateCommandState()
            {
                CommandState commandState = new CommandState(); // default: enabled but not checked
                if (commandHandler.OnUpdateCommand(menuId, commandState))
                {
                    parent.Enabled = commandState.Enabled;
                    if (parent is ToolStripButton btn)
                    {
                        btn.Checked = commandState.Checked;
                    }
                }
            }
            internal void ButtonClicked(object sender, EventArgs e)
            {
                if (sender is ToolStripSplitButton)
                {
                    ToolStripSplitButton btn = sender as ToolStripSplitButton;
                    if (!btn.ButtonPressed || lastSubMenuId == "")
                    {   // clicked on the dropdown button, or first time click in the button
                        ContextMenuWithHandler cm = MenuManager.MakeContextMenu(MenuResource.LoadMenuDefinition(menuId, false, this));
                        Control btnParent = parent.GetCurrentParent();
                        System.Drawing.Point pnt;
                        if (!btnParent.Visible)
                        {
                            pnt = btnParent.PointToScreen(new System.Drawing.Point(btn.Bounds.Left, btn.Bounds.Bottom));
                            btnParent = Application.OpenForms[0];
                            pnt = btnParent.PointToClient(pnt);
                        }
                        else
                        {
                            pnt = new System.Drawing.Point(btn.Bounds.Left, btn.Bounds.Bottom);
                        }
                        cm.Show(btnParent, pnt);
                        // if a menu item will be selected, the tagInfo.lastSubMenuId will be set to the selected menu item
                        // and next time, tagInfo.lastSubMenuId will be executed imediately
                    }
                    else
                    {   // tagInfo.lastSubMenuId contains the menu id of the last selected menu item. This will be executed
                        bool ok = commandHandler.OnCommand(lastSubMenuId);
                        // if not ok, the command has not been handled
                    }
                }
                else
                {
                    bool ok = commandHandler.OnCommand(menuId);
                    // if not ok, the command has not been handled
                }
            }
        }
        /// <summary>
        /// Make some standard toolbars, handling their commands with the provided <paramref name="commandHandler"/>
        /// </summary>
        /// <param name="name">one of: File, Edit, Zoom, Construct, Snap, Object</param>
        /// <param name="commandHandler"></param>
        /// <returns></returns>
        public static ToolStrip MakeStandardToolStrip(string name, ICommandHandler commandHandler)
        {
            switch (name)
            {
                case "File":
                    return MakeToolStrip(new string[] {
                        "MenuId.File.New",
                        "MenuId.File.Open",
                        "MenuId.File.Save",
                        "MenuId.File.Print"}, name, commandHandler);
                case "Edit":
                    return MakeToolStrip(new string[] {
                        "MenuId.Edit.Cut",
                        "MenuId.Edit.Copy",
                        "MenuId.Edit.Paste",
                        "MenuId.Edit.Undo",
                        "MenuId.Edit.Redo"}, name, commandHandler);
                case "Zoom":
                    return MakeToolStrip(new string[] {
                        "MenuId.Zoom.Total",
                        "MenuId.Zoom.Detail",
                        "MenuId.Zoom.DetailPlus",
                        "MenuId.Zoom.DetailMinus",
                        "MenuId.Repaint",
                        "MenuId.ViewPoint",
                        "MenuId.ViewFixPoint",
                        "MenuId.Scroll",
                        "MenuId.Zoom",
                        "MenuId.ZAxisUp",
                        "MenuId.Projection.Direction",
                        "MenuId.View.Split"}, name, commandHandler);
                case "Construct":
                    return MakeToolStrip(new string[] {
                        "MenuId.Select",
                        "MenuId.Constr.Point",
                        "MenuId.Constr.Line",
                        "MenuId.Constr.Rect",
                        "MenuId.Constr.Circle",
                        "MenuId.Constr.Arc",
                        "MenuId.Constr.Ellipse",
                        "MenuId.Constr.Ellipsearc",
                        "MenuId.Constr.Polyline",
                        "MenuId.Constr.BSpline.Points",
                        "MenuId.Constr.3DObjects",
                        "MenuId.Constr.Text",
                        "MenuId.Constr.Hatch",
                        "MenuId.Constr.Picture",
                        "MenuId.Constr.Dimension",
                        "MenuId.Constr.Face",
                        "MenuId.Constr.Solid",
                        "MenuId.Tools"}, name, commandHandler);
                case "Snap":
                    return MakeToolStrip(new string[] {
                        "MenuId.Activate.Grid",
                        "MenuId.Activate.Ortho",
                        "MenuId.Snap.ObjectSnapPoint",
                        "MenuId.Snap.ObjectPoint",
                        "MenuId.Snap.DropPoint",
                        "MenuId.Snap.ObjectCenter",
                        "MenuId.Snap.TangentPoint",
                        "MenuId.Snap.Intersections",
                        "MenuId.Snap.Surface"}, name, commandHandler);
                case "Object":
                    return MakeToolStrip(new string[] {
                        "MenuId.Object.Move",
                        "MenuId.Object.Rotate",
                        "MenuId.Object.Scale",
                        "MenuId.Object.Reflect",
                        "MenuId.Object.Distance",
                        "MenuId.Object.Snap"}, name, commandHandler);
            }
            return null;
        }
        /// <summary>
        /// Make a ToolStrip, which contains all the provided <paramref name="menuIds"/> and uses the provided <paramref name="commandHandler"/>
        /// </summary>
        /// <param name="menuIds">menu ids to display in thei toolstrip</param>
        /// <param name="commandHandler">command handler to handle the clicks on the buttons</param>
        /// <returns></returns>
        public static ToolStrip MakeToolStrip(string[] menuIds, string name, ICommandHandler commandHandler)
        {   // there are two kinds of buttons: simple buttons (ToolStripButton), which immediately execute the command when clicked and
            // combo buttons (ToolStripSplitButton), which show a popup menu when clicked. The latter also may change their image to 
            // display the last clicked menu item: if so, on click, they execute the last clicked menu item, if not, the show the popup menu.
            ToolStrip res = new ToolStrip();
            int buttonSize = Settings.GlobalSettings.GetIntValue("UserInterface.ToolbarButtonSize", -1);
            Size size = buttonSize > 16 ? new Size(buttonSize, buttonSize) : SvgBitmapHelper.GetToolbarTargetSize(res);
            res.Name = name;
            for (int i = 0; i < menuIds.Length; i++)
            {
                // Try SVG first (embedded), fallback to ImageList if null:
                Bitmap? bmp = SvgBitmapHelper.CreateBitmapFromEmbeddedSvg(menuIds[i], res, size, null);
                if (MenuResource.IsPopup(menuIds[i])) // this is a popup menu id. On click, we show the popup menu (sub menu)
                {
                    ToolStripSplitButton btn = new ToolStripSplitButton();
                    TagInfo tagInfo = new TagInfo(menuIds[i], commandHandler, btn, true);
                    btn.Tag = tagInfo;
                    if (bmp != null) // an SVG icon (embedded or supplied at runtime) or one of the raster images
                    {
                        btn.DisplayStyle = ToolStripItemDisplayStyle.Image;
                        btn.ImageScaling = ToolStripItemImageScaling.SizeToFit;
                        res.ImageScalingSize = size;
                        btn.Image = bmp;
                    }
                    else
                    {
                        btn.DisplayStyle = ToolStripItemDisplayStyle.Text;
                    }
                    btn.Name = StringTable.GetString(menuIds[i]); // not sure, what the name is used for
                    btn.Text = StringTable.GetString(menuIds[i]);
                    btn.Click += tagInfo.ButtonClicked;
                    res.Items.Add(btn);
                }
                else
                {
                    ToolStripButton btn = new ToolStripButton();
                    TagInfo tagInfo = new TagInfo(menuIds[i], commandHandler, btn);
                    btn.Tag = tagInfo;
                    if (bmp != null) // an SVG icon (embedded or supplied at runtime) or one of the raster images
                    {
                        btn.DisplayStyle = ToolStripItemDisplayStyle.Image;
                        btn.ImageScaling = ToolStripItemImageScaling.SizeToFit;
                        res.ImageScalingSize = size;
                        btn.Image = bmp;
                    }
                    else
                    {
                        btn.DisplayStyle = ToolStripItemDisplayStyle.Text;
                    }
                    btn.Name = StringTable.GetString(menuIds[i]);
                    btn.Text = StringTable.GetString(menuIds[i]); // will be shown as a tooltip
                    btn.Click += tagInfo.ButtonClicked;
                    res.Items.Add(btn);
                }
            }
            return res;
        }
        /// <summary>
        /// Use in OnIdle to update the state (checked, enabled) of all visible buttons
        /// </summary>
        /// <param name="toolStripPanel"></param>
        public static void UpdateCommandState(ToolStripPanel toolStripPanel)
        {
            foreach (Control control in toolStripPanel.Controls)
            {
                if (control is ToolStrip toolStrip)
                {
                    foreach (ToolStripItem item in toolStrip.Items)
                    {
                        if (item.Tag is TagInfo tagInfo)
                        {
                            tagInfo.UpdateCommandState();
                        }
                    }
                }
            }
        }
        /// <summary>
        /// The global setting with the positions of the toolbars: "Name:row,x;..." where row is the index of the
        /// toolbar row and x the offset of the toolbar in that row.
        /// </summary>
        private const string PositionsSetting = "ToolbarPositions";
        /// <summary>
        /// The saved toolbar positions by toolbar name, see <see cref="PositionsSetting"/>. Entries that cannot be read are skipped.
        /// </summary>
        private static Dictionary<string, (int row, int x)> SavedPositions()
        {
            Dictionary<string, (int row, int x)> res = new Dictionary<string, (int row, int x)>();
            string saved = Settings.GlobalSettings.GetStringValue(PositionsSetting, "");
            foreach (string position in saved.Split(';', StringSplitOptions.RemoveEmptyEntries))
            {
                int colon = position.LastIndexOf(':');
                if (colon <= 0) continue;
                string[] rowAndX = position.Substring(colon + 1).Split(',');
                if (rowAndX.Length == 2 && int.TryParse(rowAndX[0], out int row) && int.TryParse(rowAndX[1], out int x) && row >= 0)
                    res[position.Substring(0, colon)] = (row, Math.Max(x, 0));
            }
            return res;
        }
        /// <summary>
        /// Saves the positions of the toolbars in the global settings (<see cref="Settings.GlobalSettings"/>, which are
        /// written when the application closes). A toolbar that is not shown now (e.g. a dynamic one without buttons)
        /// keeps its saved position.
        /// </summary>
        /// <param name="topToolStripContainer"></param>
        public static void SaveToolbarPositions(ToolStripContainer topToolStripContainer)
        {
            Dictionary<string, (int row, int x)> positions = SavedPositions();
            ToolStripPanelRow[] rows = topToolStripContainer.TopToolStripPanel.Rows;
            for (int row = 0; row < rows.Length; row++)
            {
                foreach (Control control in rows[row].Controls)
                {
                    if (control is ToolStrip toolStrip && !string.IsNullOrEmpty(toolStrip.Name)) positions[toolStrip.Name] = (row, toolStrip.Location.X);
                }
            }
            Settings.GlobalSettings.SetValue(PositionsSetting, string.Join(";", positions.Select(p => p.Key + ":" + p.Value.row + "," + p.Value.x)));
        }
        /// <summary>
        /// The top of the given toolbar row; a row that does not exist yet starts below the last one.
        /// </summary>
        private static int RowTop(ToolStripPanel panel, int row)
        {
            ToolStripPanelRow[] rows = panel.Rows;
            if (row < rows.Length) return rows[row].Bounds.Top;
            return rows.Length == 0 ? 0 : rows[rows.Length - 1].Bounds.Bottom + 1;
        }
        /// <summary>
        /// Arranges the toolbars of the panel at their saved positions. Must be called when the panel has its final width
        /// (e.g. when the form is shown): a toolbar joined beyond the width of the panel is moved into another row.
        /// The toolbars are joined row by row from left to right, so that none pushes an already placed one aside;
        /// empty saved rows are skipped. Toolbars without a saved position follow in a row of their own.
        /// </summary>
        public static void RestoreToolbarPositions(ToolStripContainer topToolStripContainer)
        {
            Dictionary<string, (int row, int x)> saved = SavedPositions();
            ToolStripPanel panel = topToolStripContainer.TopToolStripPanel;
            List<ToolStrip> strips = panel.Rows.SelectMany(r => r.Controls).OfType<ToolStrip>().ToList(); // row by row, left to right
            if (!strips.Any(ts => saved.ContainsKey(ts.Name))) return; // nothing saved yet: keep the default layout
            List<ToolStrip> placed = strips.Where(ts => saved.ContainsKey(ts.Name)).OrderBy(ts => saved[ts.Name].row).ThenBy(ts => saved[ts.Name].x).ToList();
            List<ToolStrip> unplaced = strips.Where(ts => !saved.ContainsKey(ts.Name)).ToList();
            panel.Controls.Clear(); // removes, but does not dispose the toolbars
            List<int> savedRows = placed.Select(ts => saved[ts.Name].row).Distinct().ToList(); // ascending, as placed is sorted
            foreach (ToolStrip toolStrip in placed)
            {
                (int row, int x) = saved[toolStrip.Name];
                panel.Join(toolStrip, new Point(x, RowTop(panel, savedRows.IndexOf(row))));
            }
            int unplacedRow = panel.Rows.Length;
            int left = 0;
            foreach (ToolStrip toolStrip in unplaced)
            {
                panel.Join(toolStrip, new Point(left, RowTop(panel, unplacedRow)));
                left = toolStrip.Bounds.Right;
            }
        }
        /// <summary>
        /// Create some standard toolbars. Their saved positions are restored by <see cref="RestoreToolbarPositions"/>
        /// when the form is shown.
        /// </summary>
        /// <param name="topToolStripContainer"></param>
        /// <param name="commandHandler"></param>
        public static void CreateOrRestoreToolbars(ToolStripContainer topToolStripContainer, ICommandHandler commandHandler)
        {
            topToolStripContainer.TopToolStripPanel.Join(ToolBars.MakeStandardToolStrip("Object", commandHandler), 0);
            topToolStripContainer.TopToolStripPanel.Join(ToolBars.MakeStandardToolStrip("Zoom", commandHandler), 0);
            topToolStripContainer.TopToolStripPanel.Join(ToolBars.MakeStandardToolStrip("File", commandHandler), 0);
            topToolStripContainer.TopToolStripPanel.Join(ToolBars.MakeStandardToolStrip("Edit", commandHandler), 0);
            topToolStripContainer.TopToolStripPanel.Join(ToolBars.MakeStandardToolStrip("Snap", commandHandler), 1);
            topToolStripContainer.TopToolStripPanel.Join(ToolBars.MakeStandardToolStrip("Construct", commandHandler), 1);
        }
        /// <summary>
        /// Sets the buttons of a toolbar whose commands are only known at runtime (e.g. the templates of ShapeIt):
        /// a toolbar of that name is replaced in place, a new one goes to its saved position or else into the last row,
        /// and no menu ids remove it.
        /// </summary>
        public static void SetDynamicToolBar(ToolStripContainer topToolStripContainer, ICommandHandler commandHandler, string name, string[] menuIds)
        {
            ToolStripPanel panel = topToolStripContainer.TopToolStripPanel;
            ToolStrip existing = panel.Controls.OfType<ToolStrip>().FirstOrDefault(ts => ts.Name == name);
            Point location = Point.Empty;
            if (existing != null)
            {
                location = existing.Location;
                panel.Controls.Remove(existing);
                existing.Dispose();
            }
            if (menuIds.Length == 0) return;
            ToolStrip toolStrip = MakeToolStrip(menuIds, name, commandHandler);
            if (existing != null) panel.Join(toolStrip, location);
            else if (SavedPositions().TryGetValue(name, out (int row, int x) saved)) panel.Join(toolStrip, new Point(saved.x, RowTop(panel, saved.row)));
            else panel.Join(toolStrip, Math.Max(0, panel.Rows.Length - 1));
        }
        public static void SetToolBar(ToolStripContainer topToolStripContainer, ICommandHandler commandHandler, XmlNode definition)
        {
            topToolStripContainer.TopToolStripPanel.Controls.Clear();
            int joinrow = 0;
            int maxWidth = topToolStripContainer.TopToolStripPanel.Width;
            int currentWidth = 0;
            List<List<ToolStrip>> tsiList = new List<List<ToolStrip>>();
            tsiList.Add(new List<ToolStrip>());
            foreach (XmlNode tb in definition.ChildNodes)
            {
                List<string> items = new List<string>();
                foreach (XmlNode mi in tb.SelectNodes("MenuItem"))
                {
                    items.Add(mi.Attributes.GetNamedItem("MenuId").Value);
                }
                if (items.Count > 0)
                {
                    ToolStrip ts = MakeToolStrip(items.ToArray(), tb.Attributes.GetNamedItem("MenuId").Value, commandHandler);
                    int w = ts.Items[1].Width;
                    int tswidth = w * ts.Items.Count;
                    currentWidth += tswidth;
                    if (currentWidth > maxWidth - w)
                    {
                        currentWidth = 0;
                        joinrow += 1;
                        tsiList.Add(new List<ToolStrip>());
                    }
                    tsiList.Last().Add(ts);
                }
            }
            for (int i = 0; i < tsiList.Count; i++)
            {
                for (int j = tsiList[i].Count - 1; j >= 0; --j) // don't know why, but we must reverse the list
                {
                    topToolStripContainer.TopToolStripPanel.Join(tsiList[i][j], i);
                }
            }

        }
    }
}
