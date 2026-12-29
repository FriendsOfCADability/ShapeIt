using CADability;
using CADability.Actions;
using CADability.Attribute;
using CADability.Curve2D;
using CADability.GeoObject;
using CADability.Shapes;
using CADability.Substitutes;
using CADability.UserInterface;
using MathNet.Numerics.LinearAlgebra.Factorization;
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using System.Net;
using System.Net.Sockets;
using System.Text.Json.Nodes;
using System.Threading;
using System.Threading.Tasks;
using IOPath = System.IO.Path;
using System.Xml.Linq;
using static CADability.Projection;
using Path = CADability.GeoObject.Path;
using Point = CADability.Substitutes.Point;

namespace ShapeIt
{
    /// <summary>
    /// Class to enable Edges to reside in an <see cref="OctTree{T}"/>
    /// </summary>
    internal partial class ModellingPropertyEntries : PropertyEntryImpl, ICommandHandler
    {
        private List<IPropertyEntry> subEntries = new List<IPropertyEntry>(); // the list of property entries in this property page
        private IFrame cadFrame; // the frame (root object of cadability)
        private bool modelligIsActive; // always true: the mouse input of the SelectAction (the bottom action) is handled here
        private bool selectionTabForced;
        private Feedback feedback;
        private PickArea lastPickArea; // for ComposeModellingEntries to avoid passing it to all methods
        private Point mouseDownPosition; // to check whether the user is dragging a selection rectangle
        private int dragWidth = 5; // Delta to to check for start dragging the selection rectangle
        private Point mouseCurrentPosition; // when dragging a selection rectangle, the second point
        private bool isDragging = false; // the user is dragging a selection rectangle
        private bool isMoving = false; // the user is moving the selected objects
        private bool isHotspotMoving = false; // the user is movind a hotspot
        private GeoObjectList movingObjects = new GeoObjectList(); // a copy of the selected objects, used for moving
        private GeoPoint moveObjectsDownPoint;
        private bool downOnSelectedObjects;
        private ModOp accumulatedMovement; // when dragging objects this is the accumulation movement in respect to the original objects
        private HashSet<IGeoObject> currentlySelected = new HashSet<IGeoObject>(); // all curves, edges, faces which are currently shown in the subentries

        /// <summary>True while modelling mode is on (every click is handled by this page).</summary>
        public bool IsModellingActive => modelligIsActive;
        /// <summary>True when the modelling pick currently has something selected (curves/edges/faces shown as sub-entries).
        /// Lets the browser touch head tell a successful modelling pick from a miss (the action's own
        /// SelectedObjects list is always empty in modelling mode).</summary>
        public bool HasModellingSelection => currentlySelected.Count > 0;

        // Read access to the selection for the MCP server (document.get_selection, selector uiSelection).
        private int selectionVersion; // incremented whenever the selection changes
        private PickArea? lastClickPickArea; // pick area of the last single click (mouse or touch), null after a rectangle or programmatic selection
        private List<IGeoObject> lastClickObjects = new List<IGeoObject>(); // the objects found under the cursor by that click
        /// <summary>Monotonic counter, incremented whenever the selection is composed anew or cleared.</summary>
        internal int SelectionVersion => selectionVersion;
        /// <summary>The currently selected objects as picked: faces, curves of edges, curves, texts, solids.</summary>
        internal IReadOnlyCollection<IGeoObject> CurrentSelection => currentlySelected;
        /// <summary>Pick area of the click that made the current selection, or null when it was not made by a single click.</summary>
        internal PickArea? LastClickPickArea => lastClickPickArea;
        /// <summary>The objects found under the cursor by the last single click (see <see cref="LastClickPickArea"/>).</summary>
        internal IReadOnlyList<IGeoObject> LastClickObjects => lastClickObjects;
        /// <summary>ResourceId of the first level entry of this page that contains the current selection of the property page
        /// (e.g. "MenuId.Face", "MultipleEdges.Properties"), i.e. the category the user is focused on. Null when nothing is focused.</summary>
        internal string? FocusedCategoryResourceId
        {
            get
            {
                return FirstLevelEntryOf(FocusedEntry)?.ResourceId;
            }
        }

        private Dictionary<IGeoObject, IGeoObject> selectedSameSurfaceBudies = new Dictionary<IGeoObject, IGeoObject>();

        private GeoObjectList movingOriginals = new GeoObjectList(); // the objects, which are modified, when the current drag operation ends (empty when copies are dragged)
        private bool movingChildObject; // the current move operation is on a feature or a face, which is not in the model: copies will be added
        private HashSet<IHotSpot> activeHotspots = new HashSet<IHotSpot>();
        private IHotSpot selectedHotspot;
        private IHotSpot hotspotUnderCursor;
        private IGeoObject selectedObjectUnderCursor;
        MCPServer mcpServer;
#if !AVALONIA
        MCPServerForm? mcpServerForm = null;
#else
        MCPServerWindow? mcpServerWindow = null;
#endif
        MCPHttpServer? mcpHttpServer;
        SynchronizationContext uiContext = SynchronizationContext.Current ?? new SynchronizationContext();

        public ModellingPropertyEntries(IFrame cadFrame) : base("Modelling.Properties")
        {
            this.Frame = this.cadFrame = cadFrame;

            cadFrame.ViewsChangedEvent += ViewsChanged;
            modelligIsActive = true;
            selectionTabForced = false;

            cadFrame.ProjectOpenedEvent += OnProjectOpened;
            cadFrame.ProjectClosedEvent += OnProjectClosed;

            feedback = new Feedback();
            feedback.Attach(cadFrame.ActiveView);
            FeedbackArrow.SetNumberFormat(cadFrame);
            ViewsChanged(cadFrame); // first initialisation

            mcpServer = new MCPServer(cadFrame, cadFrame.Project, this);
            mcpServer.TemplatesChanged += RefreshTemplateCommands;
            TemplateLibrary.EnsureSetting();
            uiContext = SynchronizationContext.Current ?? new SynchronizationContext();

            LayerProperties.EnsureExists(cadFrame.Project); // for the project that is already open at startup

#if AVALONIA
            // In Avalonia, post at Background priority so the main window is fully shown first.
            Avalonia.Threading.Dispatcher.UIThread.Post(
                () => { LoadTemplateLibrary(); StartMcpHttpServer(); },
                Avalonia.Threading.DispatcherPriority.Background);
#else
            // Defer startup until after the main window is visible.
            // Application.Idle fires once all pending startup messages have been processed.
            System.Windows.Forms.Application.Idle += OnFirstIdle;
#endif
        }

#if !AVALONIA
        private void OnFirstIdle(object? sender, EventArgs e)
        {
            System.Windows.Forms.Application.Idle -= OnFirstIdle;
            LoadTemplateLibrary();
            StartMcpHttpServer();
        }
#endif

        /// <summary>
        /// Loads the shipped and the user's templates (see <see cref="TemplateLibrary"/>) once the main window is
        /// shown: the front ends have subscribed to <see cref="TemplatesChanged"/> by then and build the toolbar, and
        /// files that could not be read are reported in one message.
        /// </summary>
        private void LoadTemplateLibrary()
        {
            List<string> problems = TemplateLibrary.LoadAll(mcpServer.templates, templateFiles, mcpServer.templateTranslations);
            RememberLoaded(templateFiles.SelectMany(file => file.Names));
            if (mcpServer.templates.Count > 0) mcpServer.OnTemplatesChanged();
            if (problems.Count > 0)
                cadFrame.UIService.ShowMessageBox(string.Join(Environment.NewLine, problems), StringTable.GetString("RpcTemplate.LoadProblems"), MessageBoxButtons.OK);
        }

        private void StartMcpHttpServer()
        {
            mcpHttpServer?.Dispose();
            mcpHttpServer = null;

            int preferredPort = Settings.GlobalSettings.GetIntValue("ShapeIt.ClaudeCode.Port", 3001);
            try
            {
                int port = FindFreePort(preferredPort);
                if (port != preferredPort)
                    Settings.GlobalSettings.SetValue("ShapeIt.ClaudeCode.Port", port);

                mcpHttpServer = new MCPHttpServer(mcpServer, uiContext, port);
                mcpHttpServer.RpcCallLogger = rpcJson =>
                {
#if !AVALONIA
                    var form = mcpServerForm;
                    if (form != null && !form.IsDisposed)
                        form.AppendRpcCall(rpcJson);
#else
                    // RpcCallLogger is already posted to the UI thread via uiContext (see MCPHttpServer).
                    mcpServerWindow?.AppendRpcCall(rpcJson);
#endif
                };
                mcpHttpServer.Start();

                // The MCP server always runs so that any AI client can connect. Only when Claude
                // Code is installed do we additionally register ShapeIt in its configuration.
                if (IsClaudeCodeInstalled())
                    RegisterInClaudeCode(port);
            }
            catch (Exception ex)
            {
                System.Diagnostics.Trace.WriteLine($"[MCPHttpServer] Could not start: {ex.Message}");
                mcpHttpServer = null;
            }
        }

        // Detects Claude Code by looking for its well-known files and the CLI on PATH.
        private static bool IsClaudeCodeInstalled()
        {
            string home = Environment.GetFolderPath(Environment.SpecialFolder.UserProfile);
            if (File.Exists(IOPath.Combine(home, ".claude.json"))) return true;
            if (File.Exists(IOPath.Combine(home, ".claude", "settings.json"))) return true;

            string? pathVar = Environment.GetEnvironmentVariable("PATH");
            if (pathVar != null)
                foreach (string dir in pathVar.Split(IOPath.PathSeparator))
                    if (File.Exists(IOPath.Combine(dir, "claude.exe")) ||
                        File.Exists(IOPath.Combine(dir, "claude")))
                        return true;

            return false;
        }

        // Returns the lowest available TCP port starting from preferred.
        // Falls back to an OS-assigned port if the search range is exhausted.
        private static int FindFreePort(int preferred)
        {
            for (int port = preferred; port < preferred + 20; port++)
            {
                try
                {
                    var probe = new TcpListener(IPAddress.Loopback, port);
                    probe.Start();
                    probe.Stop();
                    return port;
                }
                catch (SocketException) { }
            }
            // Let the OS assign any free ephemeral port
            var fallback = new TcpListener(IPAddress.Loopback, 0);
            fallback.Start();
            int assigned = ((IPEndPoint)fallback.LocalEndpoint).Port;
            fallback.Stop();
            return assigned;
        }

        // Writes the ShapeIt MCP server entry into both Claude Code config files.
        private static void RegisterInClaudeCode(int port)
        {
            try
            {
                string home = Environment.GetFolderPath(Environment.SpecialFolder.UserProfile);
                string url = $"http://localhost:{port}/";

                RegisterInSettingsJson(IOPath.Combine(home, ".claude", "settings.json"), url);
                RegisterInClaudeJson(IOPath.Combine(home, ".claude.json"), home, url);
            }
            catch (Exception ex)
            {
                System.Diagnostics.Trace.WriteLine($"[MCPHttpServer] Could not update Claude Code config: {ex.Message}");
            }
        }

        // Updates ~/.claude/settings.json (used by the Claude Code CLI).
        private static void RegisterInSettingsJson(string path, string url)
        {
            JsonObject root;
            if (File.Exists(path))
                root = JsonNode.Parse(File.ReadAllText(path))?.AsObject() ?? new JsonObject();
            else
            {
                Directory.CreateDirectory(IOPath.GetDirectoryName(path)!);
                root = new JsonObject();
            }

            if (root["mcpServers"] is not JsonObject servers)
            {
                servers = new JsonObject();
                root["mcpServers"] = servers;
            }

            servers["shapeit"] = new JsonObject { ["type"] = "http", ["url"] = url };

            File.WriteAllText(path, root.ToJsonString(new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));
        }

        // Updates ~/.claude.json (used by Claude Code Desktop).
        // The home-directory entry uses forward slashes as key, matching the format written by `claude mcp add`.
        private static void RegisterInClaudeJson(string path, string home, string url)
        {
            if (!File.Exists(path)) return;

            var root = JsonNode.Parse(File.ReadAllText(path))?.AsObject();
            if (root == null) return;

            // The key may exist with either slash style depending on how it was originally created
            string keyFwd = home.Replace('\\', '/');
            string keyBack = home.Replace('/', '\\');
            JsonObject? entryFwd = root[keyFwd]?.AsObject();
            JsonObject? entryBack = root[keyBack]?.AsObject();
            JsonObject entry = entryFwd ?? entryBack ?? new JsonObject();
            if (entryFwd == null && entryBack == null)
                root[keyFwd] = entry;

            if (entry["mcpServers"] is not JsonObject servers)
            {
                servers = new JsonObject();
                entry["mcpServers"] = servers;
            }

            servers["shapeit"] = new JsonObject { ["type"] = "http", ["url"] = url };

            File.WriteAllText(path, root.ToJsonString(new System.Text.Json.JsonSerializerOptions { WriteIndented = true }));
        }

        private void OnProjectClosed(Project theProject, IFrame theFrame)
        {
            theProject.GetModel(0).RemovingGeoObjectEvent -= OnObjectRemoved;
        }

        private void OnProjectOpened(Project theProject, IFrame theFrame)
        {
            LayerProperties.EnsureExists(theProject);
            ForgetOperands(); // their layers and colors belong to the previous project
            theProject.GetModel(0).RemovingGeoObjectEvent += OnObjectRemoved;
            MCPServer previous = mcpServer;
            mcpServer = new MCPServer(theFrame, theProject, this);
            // templates belong to the application (add-ons with their toolbar), not to the project: they stay
            foreach (KeyValuePair<string, List<JsonElement>> template in previous.templates) mcpServer.templates[template.Key] = template.Value;
            previous.TemplatesChanged -= RefreshTemplateCommands;
            mcpServer.TemplatesChanged += RefreshTemplateCommands;
            if (mcpHttpServer != null)
                mcpHttpServer.Server = mcpServer;
            // CADability raises this event with an empty action stack and only sets its SelectObjectsAction, when the stack is still empty
            if (theFrame.ActiveAction == null) theFrame.SetAction(new SelectAction(this));
        }

        private void OnObjectRemoved(IGeoObject go, ref bool cancel)
        {
            Clear();
        }

        #region CADability events
        private void ViewsChanged(IFrame theFrame)
        {
            cadFrame = theFrame;
            SelectAction.Install(cadFrame, this); // the SelectAction must be the bottom action, not CADability's SelectObjectsAction
            feedback.Attach(theFrame.ActiveView);
            if (modelligIsActive && cadFrame.ActiveAction is SelectAction)
            {   // no other action is running: show the modelling entries
                cadFrame.ControlCenter.ShowPropertyPage("Action");
            }
        }

        /// <summary>
        /// Called by <see cref="SelectAction.OnActivate"/>: the SelectAction has been set or another action on top of it has been removed.
        /// Shows this entry (the selection and its modelling operations) on the property page "Action".
        /// </summary>
        /// <param name="oldActiveAction">the action, which has been removed, null when the SelectAction has been set</param>
        internal void ShowOnActionPage(CADability.Actions.Action? oldActiveAction)
        {
            if (isHotspotMoving)
            {   // the hotspot has been released: show the hotspots again
                isHotspotMoving = false;
                feedback.HideHotSpots = false;
                feedback.Refresh();
            }
            IPropertyPage? pp = cadFrame.ControlCenter.GetPropertyPage("Action");
            if (pp == null) return;
            if (propertyPage == null) // not yet on the page (it stays there while a hotspot is dragged)
            {
                if (oldActiveAction is IIntermediateConstruction ic)
                {   // the value of a property of the selected object has been constructed: select this property again
                    ShowEntries(pp);
                    IPropertyEntry handled = ic.GetHandledProperty();
                    if (handled != null)
                    {
                        pp.MakeVisible(handled);
                        pp.SelectEntry(handled);
                    }
                }
                else if (subEntries.Count > 0) PresentEntries(pp, false); // entries composed while another action was running
                else ShowEntries(pp);
            }
        }

        /// <summary>
        /// Called by <see cref="SelectAction.OnInactivate"/>: another action is set on top of the SelectAction, or the SelectAction is removed
        /// (when the project is closed). The selection is cleared and this entry is removed from the property page "Action", where the
        /// new action shows its input. An action, which constructs the value of a property of the selected object (IIntermediateConstruction),
        /// keeps the selection, and an action, which drags a hotspot ("[LeaveSelectProperties]" in its id), keeps this entry on the page.
        /// </summary>
        internal void HideFromActionPage(CADability.Actions.Action? newActiveAction)
        {
            string? newId = newActiveAction?.GetID();
            bool leaveOnPage = isHotspotMoving || (newId != null && newId.Contains("[LeaveSelectProperties]"));
            if (isHotspotMoving)
            {   // the hotspots would hide what is under the cursor, e.g. the point to snap to, while the hotspot is dragged
                feedback.HideHotSpots = true;
                feedback.Refresh();
            }
            if (leaveOnPage) return; // the hotspot action modifies the selected object, which is shown with its properties
            if (!(newActiveAction is IIntermediateConstruction))
            {
                Clear(); // the selection is not used by the new action
                cadFrame.ActiveView?.Invalidate(PaintBuffer.DrawingAspect.Select, cadFrame.ActiveView.DisplayRectangle);
            }
            else
            {   // keep the selection, but remove the feedback of the current entry
                activeHotspots.Clear();
                feedback.hotSpots.Clear();
                feedback.Clear();
                feedback.Refresh();
            }
            HideEntries();
        }
        /// <summary>
        /// Returns the point on the drawing plane of the current mouse position
        /// </summary>
        /// <param name="e"></param>
        /// <param name="vw"></param>
        /// <returns></returns>
        private GeoPoint PointOnDrawingPlane(MouseEventArgs e, IView vw)
        {
            Axis mouseBeam = vw.Projection.PointBeam(e.Location);
            return vw.Projection.DrawingPlanePoint(vw.Projection.ProjectionPlane.Intersect(mouseBeam));
        }
        private enum CursorPosition { EmptySpace, OverObject, OverSelectedObject, OverHotSpot }
        private CursorPosition GetCursorPosition(MouseEventArgs e, IView vw)
        {
            int pickRadius = cadFrame.GetIntSetting("Select.PickRadius", 5);
            PickArea pickArea = vw.Projection.GetPickSpace(new Rectangle(e.Location.X - pickRadius, e.Location.Y - pickRadius, pickRadius * 2, pickRadius * 2));
            foreach (IHotSpot hotspot in feedback.hotSpots) // only the displayed hotspots
            {
                GeoPoint hp = hotspot.GetHotspotPosition();
                if (BoundingBox.UnitBoundingCube.Contains(pickArea.ToUnitBox * hp))
                {
                    hotspotUnderCursor = hotspot;
                    return CursorPosition.OverHotSpot;
                }
            }
            foreach (IGeoObject go in DragTargets(out _))
            {   // only what may be dragged, never the curve of an edge
                if (go.HitTest(pickArea, false))
                {
                    selectedObjectUnderCursor = go;
                    return CursorPosition.OverSelectedObject;
                }
            }
            IEnumerable<Layer> visiblaLayers = new List<Layer>();
            if (vw is ModelView mv) visiblaLayers = mv.GetVisibleLayers();
            if (vw.Model.GetObjectsFromRect(pickArea, new HashSet<Layer>(visiblaLayers), PickMode.singleFaceAndCurve, null).Count > 0) return CursorPosition.OverObject;
            else return CursorPosition.EmptySpace;
        }

        /// <summary>
        /// Handles the mouse input of the <see cref="SelectAction"/>: selecting objects by click or rectangle, dragging selected objects
        /// and hotspots, and setting the cursor.
        /// </summary>
        internal void ProcessMouse(SelectAction.MouseAction mouseAction, CADability.Substitutes.MouseEventArgs e, IView vw)
        {
            if (modelligIsActive)
            {
                CursorPosition cp = GetCursorPosition(e, vw);
                if (mouseAction == SelectAction.MouseAction.MouseDown && e.Button == CADability.Substitutes.MouseButtons.Left)
                {
                    downOnSelectedObjects = false;
                    isHotspotMoving = false;
                    if (cp == CursorPosition.OverSelectedObject)
                    {
                        downOnSelectedObjects = true;
                        accumulatedMovement = ModOp.Identity;
                        moveObjectsDownPoint = PointOnDrawingPlane(e, vw);
                    }
                    if (cp == CursorPosition.OverHotSpot)
                    {
                        isHotspotMoving = true;
                        vw.Canvas?.ShowToolTip(null); // the tooltip would cover what is under the cursor while dragging
                        SelectEntryOfHotspot(hotspotUnderCursor);
                        hotspotUnderCursor.StartDrag(cadFrame);
                    }
                    mouseDownPosition = e.Location;
                }
                else if (mouseAction == SelectAction.MouseAction.MouseMove && e.Button == CADability.Substitutes.MouseButtons.Left)
                {
                    if (isDragging)
                    {
                        vw.SetCursor("SmallMove");
                        mouseCurrentPosition = e.Location;
                        feedback.selectionRectangle = Rectangle.FromLTRB(Math.Min(mouseCurrentPosition.X, mouseDownPosition.X),
                            Math.Min(mouseCurrentPosition.Y, mouseDownPosition.Y),
                            Math.Max(mouseCurrentPosition.X, mouseDownPosition.X),
                            Math.Max(mouseCurrentPosition.Y, mouseDownPosition.Y));
                        feedback.Refresh();
                    }
                    else if (isMoving)
                    {
                        if (downOnSelectedObjects)
                        {
                            if ((cadFrame.UIService.ModifierKeys & Keys.Control) == Keys.Control || movingChildObject) vw.SetCursor("MoveAndCopy");
                            else vw.SetCursor("Move");
                            MoveSelectedObjects(e, vw, false);
                        }
                    }
                    else
                    {
                        // get the cursor from the current mouse position
                        vw.SetCursor("Arrow"); // TODO: change to CursorFromMousePosition (depending on edge, face)
                    }
                    // left button is pressed and the mouse is moving. Check the distance to the last mouseDownPosition to switch on
                    // dragging mode
                    if (Math.Abs(e.X - mouseDownPosition.X) > dragWidth || Math.Abs(e.Y - mouseDownPosition.Y) > dragWidth)
                    {
                        if (downOnSelectedObjects)
                        {
                            if (!isMoving)
                            {
                                isMoving = true;
                                vw.SetCursor("Move");
                                movingObjects.Clear();
                                // the objects of the focused entry: either free model objects, which are moved,
                                // or a face or a feature, of which copies are moved
                                GeoObjectList toDrag = DragTargets(out bool dragCopies);
                                movingChildObject = dragCopies;
                                movingOriginals = dragCopies ? new GeoObjectList() : toDrag;
                                foreach (IGeoObject go in toDrag)
                                {
                                    movingObjects.Add(go.Clone());
                                }
                            }
                        }
                        else
                        {
                            isDragging = true;
                            vw.SetCursor("SmallMove");
                        }
                    }
                }
                else if (mouseAction == SelectAction.MouseAction.MouseMove && e.Button == CADability.Substitutes.MouseButtons.None)
                {
                    string cursor = GetCursor(e.Location, vw);
                    vw.SetCursor(cursor);
                    // over a hotspot ("Pen", see GetCursor) the label of its property entry is shown as tooltip
                    vw.Canvas?.ShowToolTip(cursor == "Pen" ? hotspotUnderCursor?.GetInfoText(InfoLevelMode.DetailedInfo) : null);
                }
                else if (mouseAction == SelectAction.MouseAction.MouseUp && e.Button == CADability.Substitutes.MouseButtons.Left)
                {
                    if (isMoving)
                    {
                        MoveSelectedObjects(e, vw, true);
                        return;
                    }
                    PickArea pickArea;
                    bool multiple;
                    bool onlyInside;
                    if (isDragging)
                    {
                        feedback.selectionRectangle = Rectangle.Empty;
                        feedback.Refresh();
                        isDragging = false;
                        Rectangle winrect = new Rectangle(Math.Min(mouseDownPosition.X, e.Location.X), Math.Min(mouseDownPosition.Y, e.Location.Y),
                            Math.Abs(mouseDownPosition.X - e.Location.X), Math.Abs(mouseDownPosition.Y - e.Location.Y));
                        if (winrect.Width == 0) winrect.Inflate(1, 0);
                        if (winrect.Height == 0) winrect.Inflate(0, 1);
                        pickArea = vw.Projection.GetPickSpace(winrect);
                        multiple = true;
                        onlyInside = mouseDownPosition.X < e.Location.X;
                    }
                    else
                    {
                        int pickRadius = cadFrame.GetIntSetting("Select.PickRadius", 5);
                        pickArea = vw.Projection.GetPickSpace(new Rectangle(e.Location.X - pickRadius, e.Location.Y - pickRadius, pickRadius * 2, pickRadius * 2));
                        multiple = false;
                        onlyInside = false;
                    }
                    GeoObjectList objectsUnderCursor = GetObjectsUnderCursor(e.Location, vw, pickArea, multiple, onlyInside);
                    // when only a single click (not dragging a selections rectangle) then we also want to show the parent objects (i.e. the solid)
                    // when the control key is pressed, we want to add or remove from the current selection
                    bool addOrRemove = (cadFrame.UIService.ModifierKeys & Keys.Control) == Keys.Control;
                    // the user may have switched to another property page: the selection is shown on the action page
                    if (!cadFrame.ControlCenter.GetPropertyPage("Action").IsOnTop()) cadFrame.ControlCenter.ShowPropertyPage("Action");
                    ComposeModellingEntries(objectsUnderCursor, vw, pickArea, !onlyInside, addOrRemove, singlePick: !multiple); // when should we use alsoParent==false?
                }
            }
        }

        private void MoveSelectedObjects(MouseEventArgs e, IView vw, bool mouseUp)
        {
            if (movingObjects.Count > 0)
            {
                feedback.Clear();
                GeoPoint currentPoint = PointOnDrawingPlane(e, vw);
                ModOp translate = ModOp.Translate(currentPoint - moveObjectsDownPoint);
                accumulatedMovement = translate * accumulatedMovement;
                moveObjectsDownPoint = currentPoint;
                foreach (IGeoObject go in movingObjects)
                {
                    go.Modify(translate);
                }
                feedback.ShadowFaces.AddRange(movingObjects);
                feedback.Refresh();
                if (mouseUp)
                {
                    if ((cadFrame.UIService.ModifierKeys & Keys.Control) == Keys.Control || movingChildObject)
                    {
                        cadFrame.Project.GetActiveModel().Add(movingObjects);
                        Clear();
                        ComposeModellingEntries(movingObjects, vw, null);
                    }
                    else
                    {
                        GeoObjectList l = new GeoObjectList(movingOriginals.Where(SelectionTargets.IsFreeModelObject)); // never modify parts of other objects
                        using (cadFrame.Project.Undo.UndoFrame)
                        {
                            foreach (IGeoObject go in l)
                            {
                                go.Modify(accumulatedMovement);
                            }
                        }
                        Clear();
                        ComposeModellingEntries(l, vw, null);
                    }
                    movingObjects.Clear();
                    downOnSelectedObjects = false;
                    isMoving = false;
                }
            }
        }

        /// <summary>
        /// The delete key (see <see cref="SelectAction.OnDelete"/>), see <see cref="ProcessEditKey"/>.
        /// </summary>
        internal bool OnDeleteKey()
        {
            return ProcessEditKey(new KeyEventArgs(Keys.Delete));
        }

        internal bool OnEscape()
        {
            // the following was commented out, because the shortcuts on the direct menu do the same jab
            //if (accumulatedObjects.Count > 1 && isAccumulating)
            //{
            //    StopAccumulating();
            //    IPropertyPage pp = propertyPage;
            //    if (pp != null)
            //    {
            //        pp.SelectEntry(this); // to unselect the currently selected entry and clear feedback objects
            //        subEntries.Clear();
            //        pp.Remove(this); // to reflect this newly composed entry
            //        pp.Add(this, true);
            //    }
            //    return true;
            //}
            return false;
        }

        #endregion
        #region PropertyEntry implementation
        // This object is not shown on the property page itself: it only is the (invisible) root of the tree of entries,
        // its sub entries are the first level entries of the page (see ShowEntries).
        public override PropertyEntryType Flags => PropertyEntryType.HasSubEntries;
        public override IPropertyEntry[] SubItems => PermanentEntries.Concat(subEntries).ToArray();

        private readonly List<IPropertyEntry> entriesOnPage = new List<IPropertyEntry>(); // the first level entries, which have been added to propertyPage

        /// <summary>
        /// Shows the <see cref="PermanentEntries"/> and the current <see cref="subEntries"/> as first level entries on the property page <paramref name="pp"/>,
        /// replacing the entries shown before. <see cref="PropertyEntryImpl.propertyPage"/> is set while the entries are shown,
        /// also when there are none. No entry is selected afterwards.
        /// </summary>
        private void ShowEntries(IPropertyPage pp)
        {
            if (propertyPage != pp) HideEntries();
            else
            {
                pp.Selected = null!; // the page doesn't unselect a removed entry
                foreach (IPropertyEntry entry in entriesOnPage) pp.Remove(entry);
                entriesOnPage.Clear();
            }
            if (propertyPage == null)
            {
                propertyPage = pp;
                pp.OnPreProcessKeyDown += OnPreProcessKeyDown;
                pp.OnSelectionChanged += OnSelectionChanged;
            }
            UpdatePermanentEntries();
            entriesOnPage.AddRange(SubItems);
            foreach (IPropertyEntry entry in entriesOnPage) pp.Add(entry, false); // keeps the open state of the entry
            // Add selects the added entry, but no entry may have the focus until the caller or the user selects one: a selected
            // entry shows its feedback (e.g. "show hidden objects" highlights the hidden objects) and determines the targets of
            // the edit keys (see KeyTargets).
            pp.Selected = null!;
            // remove the feedback of the entries shown before (e.g. the highlighting of the selected objects)
            feedback.Clear();
            cadFrame.ActiveView?.Invalidate(PaintBuffer.DrawingAspect.Select, cadFrame.ActiveView.DisplayRectangle);
        }

        /// <summary>
        /// Removes the entries shown by <see cref="ShowEntries"/> from the property page.
        /// </summary>
        private void HideEntries()
        {
            IPropertyPage pp = propertyPage;
            if (pp == null) return;
            foreach (IPropertyEntry entry in entriesOnPage) pp.Remove(entry);
            entriesOnPage.Clear();
            pp.OnPreProcessKeyDown -= OnPreProcessKeyDown;
            pp.OnSelectionChanged -= OnSelectionChanged;
            propertyPage = null;
        }

        /// <summary>
        /// The selected entry of the property page, if it is one of the entries of this tree (shown or not), otherwise null.
        /// </summary>
        private IPropertyEntry? FocusedEntry
        {
            get
            {
                IPropertyEntry? pe = propertyPage?.GetCurrentSelection();
                if (pe == null || FindParent(this, pe) == null) return null;
                return pe;
            }
        }

        /// <summary>
        /// The first level entry, which is or contains <paramref name="pe"/>, null if <paramref name="pe"/> is not in this tree.
        /// </summary>
        private IPropertyEntry? FirstLevelEntryOf(IPropertyEntry? pe)
        {
            while (pe != null)
            {
                IPropertyEntry parent = FindParent(this, pe);
                if (parent == this) return pe;
                pe = parent;
            }
            return null;
        }

        /// <summary>
        /// The parent entry of <paramref name="entry"/> in this tree: this object for a first level entry, null if not in this tree.
        /// IPropertyEntry.Parent cannot be used, the property page sets the Parent of every shown entry to the page itself.
        /// </summary>
        internal IPropertyEntry? ParentOf(IPropertyEntry entry) => FindParent(this, entry);

        /// <summary>
        /// We need this, because IPropertyEntry.Parent is not correct implemented
        /// </summary>
        /// <param name="fromHere"></param>
        /// <param name="findThis"></param>
        /// <returns></returns>
        private IPropertyEntry FindParent(IPropertyEntry fromHere, IPropertyEntry findThis)
        {
            if (fromHere.Flags.HasFlag(PropertyEntryType.HasSubEntries))
            {
                for (int i = 0; i < fromHere.SubItems.Length; i++)
                {
                    if (fromHere.SubItems[i] == findThis) return fromHere;
                    IPropertyEntry found = FindParent(fromHere.SubItems[i], findThis);
                    if (found != null) return found;
                }
            }
            return null;
        }

        private void OnSelectionChanged(IPropertyEntry unselected, IPropertyEntry selected)
        {
            // the selection of property entries has changed. Is there a single IGeoObject selected, which could show hotspots?
            bool canShowHotspots = false;
            if (selected != null)
            {
                IPropertyEntry current = selected;
                while (current != null)
                {
                    if (current is IDisplayHotSpots)
                    {
                        canShowHotspots = true;
                        break;
                    }
                    current = FindParent(this, current);
                }
            }
            // activeHotspots reflects the opened entries (HotspotChanged), so it is kept: when the selection returns
            // into the object, its hotspots are shown again
            if (canShowHotspots != feedback.hotSpots.Count > 0)
            {
                feedback.hotSpots = canShowHotspots ? activeHotspots.ToList() : new List<IHotSpot>();
                feedback.Refresh();
            }
        }
        #endregion
        private GeoObjectList GetObjectsUnderCursor(Point mousePoint, IView vw, PickArea pickArea, bool multiple, bool onlyInside)
        {
            IEnumerable<Layer> visiblaLayers = new List<Layer>();
            if (vw is ModelView mv) visiblaLayers = mv.GetVisibleLayers();
            return PickDepthFilter.ObjectsUnderCursor(vw.Model, pickArea, new HashSet<Layer>(visiblaLayers), multiple, onlyInside);
        }
        private string GetCursor(Point location, IView vw)
        {
            int pickRadius = cadFrame.GetIntSetting("Select.PickRadius", 5);
            PickArea pickArea = vw.Projection.GetPickSpace(new Rectangle(location.X - pickRadius, location.Y - pickRadius, pickRadius * 2, pickRadius * 2));
            foreach (IHotSpot hotspot in feedback.hotSpots) // only the displayed hotspots
            {
                GeoPoint hp = hotspot.GetHotspotPosition();
                if (BoundingBox.UnitBoundingCube.Contains(pickArea.ToUnitBox * hp))
                {
                    hotspotUnderCursor = hotspot;
                    return "Pen";
                }
            }
            foreach (IGeoObject go in DragTargets(out _))
            {   // only what may be dragged, never the curve of an edge
                if (go.HitTest(pickArea, false))
                {
                    selectedObjectUnderCursor = go;
                    return "Move";
                }
            }
            IEnumerable<Layer> visiblaLayers = new List<Layer>();
            if (vw is ModelView mv) visiblaLayers = mv.GetVisibleLayers();
            if (vw.Model.GetObjectsFromRect(pickArea, new HashSet<Layer>(visiblaLayers), PickMode.singleFaceAndCurve, null).Count > 0) return "Hand";
            else return "Arrow";
        }

        private string resourceIdOfLastSelectedCategory = String.Empty; // what was selected last time? edge, face, solid etc.
        private void ComposeModellingEntries(GeoObjectList objectsUnderCursor, IView vw, PickArea? pickArea, bool alsoParent = true, bool addRemove = false, bool preferMostSpecific = false, bool singlePick = false)
        {   // a mouse left button up took place. Compose all the entries for objects, which can be handled by
            // the object(s) under the mouse cursor
            // preferMostSpecific (touch picking): pre-select strictly by the edge->curve->face->solid
            // priority instead of sticking to the last selected category — a finger that lands near an
            // edge means the edge, even if a face was selected before.
            // singlePick: the objects were picked by a single click (not a rectangle, not programmatically),
            // pickArea is then the click position, which the MCP server reports as the picked point.
            ++selectionVersion;
            shownPathCurve = (null, -1, GeoPoint.Invalid, null, 0);
            if (singlePick && pickArea != null)
            {
                lastClickPickArea = pickArea;
                lastClickObjects = new List<IGeoObject>(objectsUnderCursor);
            }
            else
            {
                lastClickPickArea = null;
                lastClickObjects = new List<IGeoObject>();
            }
            // what to focus after the selection changed?
            IPropertyEntry? pe = FirstLevelEntryOf(FocusedEntry);
            if (pe != null && subEntries.Contains(pe)) resourceIdOfLastSelectedCategory = pe.ResourceId; // resource id of what is currently selected, if objectsUnderCursor was removed


            Axis clickBeam = Axis.InvalidAxis;
            if (pickArea != null)
            {
                lastPickArea = pickArea;
                clickBeam = new Axis(pickArea.FrontCenter, pickArea.Direction);
            }
            subEntries.Clear(); // build a new list of modelling properties
            activeHotspots.Clear(); // something in the selection of objects has changed. Remove all hotspots
            feedback.hotSpots.Clear();
            feedback.Refresh();

            // complete the same surface faces and edges in objectsUnderCursor
            Dictionary<IGeoObject, IGeoObject> sameSurfaceBudies = new Dictionary<IGeoObject, IGeoObject>();
            for (int i = objectsUnderCursor.Count - 1; i >= 0; --i)
            {
                if (objectsUnderCursor[i] is ICurve crv)
                {
                    if ((crv as IGeoObject).Owner is Edge edg)
                    {
                        HashSet<Edge> connectedSameGeometryEdges = Shell.ConnectedSameGeometryEdges(new Edge[] { edg });
                        connectedSameGeometryEdges.ExceptWith(new Edge[] { edg });
                        foreach (Edge ec in connectedSameGeometryEdges)
                        {
                            sameSurfaceBudies[objectsUnderCursor[i]] = ec.Curve3D as IGeoObject; // there could be multiple, this is not implemented yet
                        }
                    }
                }
                if (objectsUnderCursor[i] is Face fc)
                {
                    foreach (Face fs in fc.GetSameSurfaceConnected())
                    {
                        sameSurfaceBudies[objectsUnderCursor[i]] = fc; // there could be multiple, this is not implemented yet
                    }
                }
            }
            if (addRemove)
            {   // remove those objects, which are already selected and add the objectsUnderCursor
                HashSet<IGeoObject> common = new HashSet<IGeoObject>(currentlySelected.Intersect(objectsUnderCursor));
                currentlySelected.UnionWith(objectsUnderCursor);
                currentlySelected.ExceptWith(common);
                foreach (var kvp in sameSurfaceBudies)
                {
                    selectedSameSurfaceBudies[kvp.Key] = kvp.Value;
                }
            }
            else
            {   // the old selection is replaced by the new selection
                currentlySelected.Clear();
                currentlySelected.UnionWith(objectsUnderCursor);
                selectedSameSurfaceBudies = sameSurfaceBudies;
            }

            // show actions for all vertices, edges, faces and curves in 
            // distibute objects into their categories
            List<Face> faces = new List<Face>();
            List<Shell> shells = new List<Shell>(); // only Shells, which are not part of a Solid
            HashSet<Solid> solids = new HashSet<Solid>();
            List<Face> axis = new List<Face>(); // the axis of these faces, which may be cylindrical, conical or toroidal
            List<Line> axisLines = new List<Line>(); // the selected axis lines (see Shell.FeatureAxis)
            List<Edge> edges = new List<Edge>();
            List<ICurve> curves = new List<ICurve>(); // curves, but not axis
            List<Text> texts = new List<Text>(); // Text objects, to extrude
            Dictionary<Solid, List<Face>> solidToFaces = new Dictionary<Solid, List<Face>>();

            // A selected axis is equivalent to the selection of all its faces: the axis is replaced by its faces,
            // which are then categorized like any other selected face. The faces are also kept in "axis" for menus
            // that refer to the axis itself.
            HashSet<IGeoObject> toCategorize = new HashSet<IGeoObject>();
            foreach (IGeoObject go in currentlySelected)
            {
                if (go is ICurve && !(go.Owner is Edge) && go.UserData.GetData("CADability.AxisOf") is Face[] facesWithAxis)
                {
                    axis.AddRange(facesWithAxis);
                    if (go is Line axisLine) axisLines.Add(axisLine);
                    toCategorize.UnionWith(facesWithAxis);
                }
                else toCategorize.Add(go);
            }

            foreach (IGeoObject go in toCategorize)
            {
                if (go is Solid sld)
                {
                    solids.Add(sld);
                }
                else if (go is Face fc)
                {
                    faces.Add(fc);
                    if (fc.Owner is Shell sh)
                    {
                        if (sh.Owner is Solid solid)
                        {
                            if (alsoParent || solid.HitTest(pickArea, true))
                            {
                                solids.Add(solid);
                                if (!solidToFaces.TryGetValue(solid, out List<Face>? fcs)) solidToFaces[solid] = fcs = new List<Face>();
                                fcs.Add(fc);
                            }
                        }
                        else shells.Add(sh);
                    }
                }
                else if (go is ICurve crv)
                {
                    if (go.Owner is Edge edge)
                    {
                        if (!edge.ConnectsSameSurfaces()) edges.Add(edge);
                    }
                    else
                    {
                        curves.Add(crv);
                    }
                }
                else if (go is Text text)
                {
                    texts.Add(text);
                }
            }

            // What would we select
            string possibleSelectionId = string.Empty;
            if (edges.Count > 0) possibleSelectionId = "MultipleEdges.Properties" + "|" + "MenuId.Edge";
            else if (curves.Count > 0) possibleSelectionId = "MultipleCurves.Properties" + "|" + "MenuId.CurveMenus";
            else if (faces.Count > 0) possibleSelectionId = "MultipleFaces.Properties" + "|" + "MenuId.Face";
            else if (solids.Count > 0) possibleSelectionId = "MultipleSolids.Properties" + "|" + "MenuId.Solid";
            if (texts.Count > 0) possibleSelectionId = "MenuId.TextMenus";


            // find features from either edges or faces
            if (edges.Count > 0) // are there features defined by the selected edges?
            {
                Shell edgesShell = (edges.First().Owner as Face).Owner as Shell;
                HashSet<Edge> connectedEdges = Shell.ConnectedSameGeometryEdges(edges); // add all faces which have the same surface and are connected
                if (edgesShell != null)
                {
                    try
                    {
                        if (edgesShell.FeatureFromLoops(connectedEdges, out IEnumerable<Face> featureFaces, out List<Face> connection, out bool isGap))
                        {
                            // there is a feature
                            IPropertyEntry fp = GetFeatureProperties(vw, featureFaces, connection, isGap, axisLines);
                            if (fp != null && fp.SubItems.Length > 0) subEntries.Add(fp);
                        }
                    }
                    catch (Exception ex) { }
                    ;
                }
            }
            if (faces.Count > 0) // are there features defined by the selected faces?
            {
                // a selected face that belongs to a named feature (e.g. one made by a template) shows that feature
                HashSet<string> shownFeatures = new HashSet<string>();
                foreach (Face face in faces)
                {
                    if (!(face.Owner is Shell featureShell)) continue;
                    try
                    {
                        if (featureShell.FeatureOfFace(face, out string featureName, out List<Face> featureFaces, out List<Face> caps, out bool isGap)
                            && shownFeatures.Add(featureName))
                        {
                            IPropertyEntry fp = GetFeatureProperties(vw, featureFaces, caps, isGap, axisLines);
                            if (fp != null && fp.SubItems.Length > 0)
                            {
                                subEntries.Add(fp);
                                axisLines.RemoveAll(l => AxisBelongsTo(l, featureFaces)); // this axis already has its feature menu
                            }
                        }
                    }
                    catch (Exception) { } // like the features found from edges: a feature that cannot be made is not offered
                }
                // a selected axis, which doesn't belong to a named feature: the feature made by the faces of the axis
                foreach (Line axisLine in axisLines.ToArray())
                {
                    if (!(axisLine.UserData.GetData("CADability.AxisOf") is Face[] axisFaces) || axisFaces.Length == 0) continue;
                    if (!(axisFaces[0].Owner is Shell axisShell)) continue;
                    try
                    {
                        if (axisShell.FeatureFromFaces(axisFaces, out IEnumerable<Face> featureFaces, out List<Face> connection, out bool isGap)
                            && AxisBelongsTo(axisLine, featureFaces))
                        {
                            IPropertyEntry fp = GetFeatureProperties(vw, featureFaces, connection, isGap, new Line[] { axisLine });
                            if (fp != null && fp.SubItems.Length > 0) subEntries.Add(fp);
                        }
                    }
                    catch (Exception) { }
                }
                Shell facesShell = faces.First().Owner as Shell;
                //if (facesShell != null)
                //{
                //    HashSet<Face> connectedFaces = Shell.ConnectedSameGeometryFaces(faces); // add all faces which have the same surface and are connected
                //    try
                //    {
                //        if (facesShell.FeatureFromFaces(connectedFaces, out IEnumerable<Face> featureFaces, out List<Face> connection, out bool isGap))
                //        {
                //            // there is a feature. Multiple different features are not considered, we would need FeaturesFromFaces
                //            // which would return more than one feature
                //            IPropertyEntry fp = GetFeatureProperties(vw, featureFaces, connection, isGap);
                //            if (fp != null && fp.SubItems.Length > 0) subEntries.Add(fp);
                //        }
                //    }
                //    catch (Exception ex) { }
                //    ;
                //}
            }
            // Add the menus for Faces.
            // Connected faces with the same surface (e.g. the two halves of a cylinder, typically both selected by an axis)
            // get a single entry: GetFaceProperties handles the whole group anyway. A directly selected face is preferred
            // as the representative of its group.
            List<Face> faceRepresentatives = new List<Face>();
            HashSet<Face> represented = new HashSet<Face>();
            foreach (Face face in faces.OrderBy(f => currentlySelected.Contains(f) ? 0 : 1))
            {
                if (represented.Contains(face)) continue;
                faceRepresentatives.Add(face);
                represented.UnionWith(Shell.ConnectedSameGeometryFaces(new Face[] { face }));
            }
            if (faceRepresentatives.Count > 1)
            {
                SelectEntry multipleFaces = new SelectEntry("MultipleFaces.Properties", true);
                multipleFaces.Targets = SelectionTargets.For(faces, dragCopies: true); // faces of a shell are dragged as copies
                multipleFaces.Label = StringTable.GetFormattedString("MultipleFaces.Properties", faceRepresentatives.Count);
                multipleFaces.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected)
                    {
                        feedback.FrontFaces.AddRange(faces);
                    }
                    feedback.Refresh();
                    return true;
                };
                multipleFaces.Add(GetFacesProperties(faces, vw, clickBeam));
                if (faceRepresentatives.Count < 5)
                {   // it takes too long when many faces are selected
                    foreach (Face face in faceRepresentatives)
                    {
                        multipleFaces.Add(GetFaceProperties(vw, face, clickBeam));
                    }
                }
                subEntries.Add(multipleFaces);
            }
            else if (faceRepresentatives.Any()) subEntries.Add(GetFaceProperties(vw, faceRepresentatives[0], clickBeam));
            // add the menus for Edges
            if (edges.Count > 1)
            {
                SelectEntry multipleEdges = new SelectEntry("MultipleEdges.Properties", true);
                multipleEdges.Targets = SelectionTargets.For(edges.Select(e => e.Curve3D as IGeoObject)); // edges can only be copied, never modified
                multipleEdges.Label = StringTable.GetFormattedString("MultipleEdges.Properties", edges.Count);
                GeoObjectList select = Helper.ThickCurvesFromEdges(edges);
                multipleEdges.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected)
                    {   // several objects are shown green, like several faces or solids
                        feedback.FrontFaces.AddRange(select);
                    }
                    feedback.Refresh();
                    return true;
                };
                multipleEdges.Add(GetEdgesProperties(edges.Select(e => e.Curve3D).ToList()));
                foreach (Edge edg in edges)
                {
                    multipleEdges.Add(GetEdgeProperties(vw, edg, clickBeam));
                }
                subEntries.Add(multipleEdges);
            }
            else if (edges.Any()) subEntries.AddIfNotNull(GetEdgeProperties(vw, edges.First(), clickBeam));

            // add the menus for Solids 
            if (solids.Count > 1)
            {
                SelectEntry multipleSolids = new SelectEntry("MultipleSolids.Properties", true);
                multipleSolids.Targets = SelectionTargets.For(solids);
                multipleSolids.Label = StringTable.GetFormattedString("MultipleSolids.Properties", solids.Count);
                multipleSolids.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected)
                    {
                        feedback.FrontFaces.AddRange(solids);
                    }
                    feedback.Refresh();
                    return true;
                };
                multipleSolids.Add(GetSolidsProperties(solids.ToList(), vw));
                foreach (Solid sld in solids)
                {
                    multipleSolids.Add(GetSolidProperties(vw, sld, solidToFaces.TryGetValue(sld, out List<Face> found) ? found : null));
                }
                subEntries.Add(multipleSolids);
            }
            else if (solids.Any()) subEntries.Add(GetSolidProperties(vw, solids.First(), solidToFaces.TryGetValue(solids.First(), out List<Face> found) ? found : null));

            bool suppresRuledSolid = false;
            switch (curves.Count)
            {
                case 0: break;
                case 1:
                    subEntries.Add(GetCurveProperties(vw, curves[0], suppresRuledSolid));
                    break;
                default: // which is >1, but only in C# Version 9
                    SelectEntry multipleCurves = new SelectEntry("MultipleCurves.Properties", true);
                    multipleCurves.Targets = SelectionTargets.For(curves.Cast<IGeoObject>());
                    multipleCurves.Label = StringTable.GetFormattedString("MultipleCurves.Properties", curves.Count);
                    GeoObjectList select = Helper.ThickCurvesFromCurves(curves);
                    multipleCurves.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected)
                        {   // several objects are shown green, like several faces or solids
                            feedback.FrontFaces.AddRange(select);
                        }
                        feedback.Refresh();
                        return true;
                    };
                    multipleCurves.Add(GetCurvesProperties(curves.ToList(), vw));
                    foreach (ICurve crv in curves)
                    {
                        multipleCurves.Add(GetCurveProperties(vw, crv, true));
                    }
                    subEntries.Add(multipleCurves);
                    break;
            }
            for (int i = 0; i < texts.Count; i++)
            {
                AddTextProperties(vw, texts[i]);
            }



            subEntries.RemoveAll(entry => entry == null);
            lastPossibleSelectionId = possibleSelectionId;
            IPropertyPage pp = propertyPage;
            if (pp != null) PresentEntries(pp, preferMostSpecific);
            // else: another action is running, the entries will be shown, when the SelectAction is active again (see ShowOnActionPage)
        }

        private string lastPossibleSelectionId = string.Empty; // the entry to select by the edge->curve->face->solid priority, see PresentEntries

        /// <summary>
        /// Shows the newly composed entries on the property page <paramref name="pp"/>: the first level entries are closed, except the one
        /// of the last selected category (or the one by the edge->curve->face->solid priority), which is opened and selected.
        /// </summary>
        private void PresentEntries(IPropertyPage pp, bool preferMostSpecific)
        {
            string possibleSelectionId = lastPossibleSelectionId;
            {
                ShowEntries(pp); // replaces the entries shown before
                // close all first level entries
                for (int i = 0; i < subEntries.Count; ++i)
                {
                    pp.OpenSubEntries(subEntries[i], false);
                }
                bool found = false;
                // first try with resourceIdOfEntryToSelect, which was the last selected category, if not possible then try with possibleSelectionId, which is the edge->face->solid priority
                foreach (String resIdToSearchFor in preferMostSpecific
                    ? new string[] { possibleSelectionId }
                    : new string[] { resourceIdOfLastSelectedCategory, possibleSelectionId })
                {
                    for (int i = 0; i < subEntries.Count; i++)
                    {
                        if (resIdToSearchFor.Contains(subEntries[i].ResourceId))
                        {
                            pp.OpenSubEntries(subEntries[i], true);
                            if (subEntries[i].ResourceId == "MenuId.CurveMenus")
                            {   // there is only a single curve selected: also open the curve properties to show the hotspots
                                for (int j = 0; j < subEntries[i].SubItems.Length; j++)
                                {
                                    if (subEntries[i].SubItems[j] is IDisplayHotSpots)
                                    {
                                        pp.OpenSubEntries(subEntries[i].SubItems[j], true);
                                    }
                                }
                            }
                            pp.SelectEntry(subEntries[i]);
                            found = true;
                            break;
                        }
                    }
                    if (found) break;
                }
                foreach (IPropertyEntry entry in subEntries) CollapseTooLongSubentries(pp, entry);
            }
        }

        const int maxNumSubentries = 10;
        private void CollapseTooLongSubentries(IPropertyPage pp, IPropertyEntry entry)
        {
            if (entry.IsOpen)
            {
                // the menu of a single curve stays open: with the distances and radii of a path it may be longer
                if (entry.SubItems.Length > maxNumSubentries && entry.ResourceId != "MenuId.CurveMenus")
                {
                    pp.OpenSubEntries(entry, false);
                }
                else
                {
                    for (int i = 0; i < entry.SubItems.Length; i++)
                    {
                        CollapseTooLongSubentries(pp, entry.SubItems[i]);
                    }
                }
            }
        }

        private IPropertyEntry[] GetFacesProperties(List<Face> faces, IView vw, Axis clickBeam)
        {
            List<IPropertyEntry> res = new List<IPropertyEntry>();
            Shell facesShell = faces.First().Owner as Shell;
            if (facesShell != null)
            {
                HashSet<Face> connectedFaces = Shell.ConnectedSameGeometryFaces(faces); // add all faces which have the same surface and are connected
                //if (facesShell.FeatureFromFaces(connectedFaces, out IEnumerable<Face> featureFaces, out List<Face> connection, out bool isGap))
                //{
                //    // there is a feature. Multiple different features are not considered, we would need FeaturesFromFaces
                //    // which would return more than one feature
                //    try
                //    {
                //        IPropertyEntry fp = GetFeatureProperties(vw, featureFaces, connection, isGap);
                //        if (fp != null && fp.SubItems.Length > 0) res.Add(fp);
                //    }
                //    catch (Exception ex) { } // TODO: there should be no exceptions, but sometimes are: check!
                //}
                if (ParametricsRadiusAction.HaveCommonRadius(connectedFaces, out bool areFillets))
                {
                    res.Add(GetCommonRadiusMenu(facesShell, connectedFaces, areFillets, vw, clickBeam));
                }
            }
            return res.ToArray();
        }

        /// <summary>
        /// The menu to change the radius or diameter of several cylindrical faces at once,
        /// see <see cref="ParametricsRadiusAction.HaveCommonRadius(IEnumerable{Face}, out bool)"/>
        /// </summary>
        private IPropertyEntry GetCommonRadiusMenu(Shell shell, HashSet<Face> cylinders, bool areFillets, IView vw, Axis clickBeam)
        {
            // the dimension arrow is displayed at the cylinder which has been clicked
            Face touchedFace = cylinders.First();
            GeoPoint touchingPoint = GeoPoint.Invalid;
            if (clickBeam.Location.IsValid && !clickBeam.Direction.IsNullVector())
            {
                double minPos = double.MaxValue;
                foreach (Face face in cylinders)
                {
                    foreach (GeoPoint2D ip in face.Surface.GetLineIntersection(clickBeam.Location, clickBeam.Direction))
                    {
                        GeoPoint2D uv = ip;
                        if (!face.Contains(ref uv, true)) continue;
                        GeoPoint p = face.Surface.PointAt(uv);
                        double pos = Geometry.LinePar(clickBeam.Location, clickBeam.Direction, p);
                        if (pos < minPos)
                        {
                            minPos = pos;
                            touchedFace = face;
                            touchingPoint = p;
                        }
                    }
                }
            }
            if (!touchingPoint.IsValid) touchingPoint = touchedFace.Surface.PointAt(touchedFace.Area.GetSomeInnerPoint());
            Face[] arrowFaces = Shell.ConnectedSameGeometryFaces(new Face[] { touchedFace }).ToArray();

            HashSet<Face> toModify = cylinders;
            if (areFillets)
            {   // like with a single fillet: the connected fillets must also change their radius
                toModify = new HashSet<Face>();
                foreach (Face face in cylinders) CollectConnectedFillets(face, toModify);
            }
            Face[] facesToModify = toModify.ToArray();

            DirectMenuEntry changeRadius = new DirectMenuEntry(areFillets ? "MenuId.MultipleFaces.FilletRadius" : "MenuId.MultipleFaces.Diameter");
            changeRadius.ExecuteMenu = (frame) =>
            {
                frame.SetAction(new ParametricsRadiusAction(facesToModify, cadFrame, areFillets, touchingPoint, arrowFaces));
                return true;
            };
            changeRadius.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.AddRange(facesToModify);
                    feedback.Arrows.AddRange(FeedbackArrow.MakeLengthArrow(shell, arrowFaces.First(), arrowFaces.Last(), null, GeoVector.NullVector, touchingPoint, vw, FeedbackArrow.ArrowFlags.firstRed | FeedbackArrow.ArrowFlags.secondRed));
                }
                feedback.Refresh();
                return true;
            };
            return changeRadius;
        }
        private IPropertyEntry[] GetSolidsProperties(List<Solid> solids, IView vw)
        {
            List<IPropertyEntry> res = new List<IPropertyEntry>();

            res.Add(ModifyMenu(solids));

            DirectMenuEntry uniteAll = new DirectMenuEntry("MenuId.Solid.UniteAll"); // unite all solids
            uniteAll.IsSelected = (selected, frame) =>
            {   // this is the standard selection behaviour for BRep operations
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.AddRange(solids);
                }
                feedback.Refresh();
                return true;
            };
            uniteAll.ExecuteMenu = (frame) =>
            {
                using (cadFrame.Project.Undo.UndoFrame)
                {
                    List<Solid> originalSolids = new List<Solid>(solids);
                    bool found = true;
                    while (found)
                    {
                        found = false;
                        for (int i = 0; i < solids.Count - 1; i++)
                        {
                            for (int j = i + 1; j < solids.Count; j++)
                            {
                                BooleanOperation bo = new BooleanOperation();
                                bo.SetShells(solids[i].Shells[0], solids[j].Shells[0], BooleanOperation.Operation.testonly);
                                if (bo.GetCollision(out _))
                                {
                                    Solid union = NewBooleanOperation.Unite(solids[i], solids[j]);
                                    if (union != null && union.Shells.Length > 0 && !union.Shells[0].HasOpenEdgesExceptPoles())
                                    {
                                        solids.RemoveAt(j);
                                        solids.RemoveAt(i);
                                        solids.Add(union);
                                        found = true;
                                        break;
                                    }
                                }
                            }
                            if (found) break;
                        }
                    }
                    if (solids.Count < originalSolids.Count)
                    {
                        Clear(); // clear the control center menu
                        var owner = originalSolids[0].Owner; // usually the model
                        for (int i = 0; i < originalSolids.Count; ++i) owner.Remove(originalSolids[i]); // remove the originals from the model
                        for (int i = 0; i < solids.Count; i++) owner.Add(solids[i]); // add the united solids to the model
                        ComposeModellingEntries(new GeoObjectList(solids), frame.ActiveView, null, false, false); // show the resulting solids in the controlcenter
                    }
                }
                return true;
            };
            res.Add(uniteAll);

            DirectMenuEntry mapToCurve = new DirectMenuEntry("MenuId.Solids.MapToCurve"); // unite all solids
            mapToCurve.IsSelected = (selected, frame) =>
            {   // this is the standard selection behaviour for BRep operations
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.AddRange(solids);
                }
                feedback.Refresh();
                return true;
            };
            mapToCurve.ExecuteMenu = (frame) =>
            {
                frame.SetAction(new MapToCurveAction(solids));
                return true;
            };
            res.Add(mapToCurve);

            DirectMenuEntry exportSTL = new DirectMenuEntry("MenuId.Export.Solid"); // export this solids to a stl or step file
            exportSTL.ExecuteMenu = (frame) =>
            {   // show open file dialog
                string filter = StringTable.GetString("File.STEP.Filter") + "|" + StringTable.GetString("File.STL.Filter");

                int filterIndex = 1;
                string filename = frame.Project.FileName;
                while (!string.IsNullOrEmpty(System.IO.Path.GetExtension(filename))) filename = System.IO.Path.GetFileNameWithoutExtension(filename);

                if (cadFrame.UIService.ShowSaveFileDlg("MenuId.Export", StringTable.GetString("MenuId.Export"), filter, ref filterIndex, ref filename) == DialogResult.OK
                    && filename != null)
                {
                    switch (filterIndex)
                    {
                        case 1:
                            {
                                Project stepProject = Project.CreateSimpleProject();
                                Model model = stepProject.GetActiveModel();
                                foreach (Solid sld in solids)
                                {
                                    model.Add(sld.Clone()); // add a clone, otherwise sld will be removed from the current model
                                }
                                ExportStep exportStep = new ExportStep();
                                exportStep.WriteToFile(filename, stepProject);
                            }
                            break;
                        case 2:
                            using (PaintToSTL pstl = new PaintToSTL(filename, Settings.GlobalSettings.GetDoubleValue("Export.STL.Precision", 0.005)))
                            {
                                pstl.Init();
                                foreach (Solid sld in solids)
                                {
                                    sld.PaintTo3D(pstl);
                                }
                            }
                            break;
                    }
                }
                return true;
            };
            exportSTL.IsSelected = (selected, frame) =>
            {   // this is the standard selection behaviour for BRep operations
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.AddRange(solids);
                }
                feedback.Refresh();
                return true;
            };
            res.Add(exportSTL);

            DirectMenuEntry mhhide = new DirectMenuEntry("MenuId.Solid.Hide"); // hide this solid
            mhhide.ExecuteMenu = (frame) =>
            {
                foreach (Solid sld in solids)
                {
                    if (!sld.UserData.ContainsData("CADability.OriginalLayer"))
                    {
                        if (sld.Layer == null)
                        {
                            Style sldstl = frame.Project.StyleList.GetDefault(Style.EDefaultFor.Solids);
                            if (sldstl != null && sldstl.Layer != null) sld.Layer = sldstl.Layer;
                        }
                        sld.UserData.Add("CADability.OriginalLayer", sld.Layer);
                    }
                    Layer layer = frame.Project.LayerList.CreateOrFind("CADability.Hidden");
                    sld.Layer = layer;
                    if (frame.ActiveView is ModelView mv) mv.SetLayerVisibility(layer, false);
                }
                ComposeModellingEntries(new GeoObjectList(), vw, null);
                return true;
            };
            res.Add(mhhide);


            return res.ToArray();
        }

        private IPropertyEntry[] GetEdgesProperties(List<ICurve> curves)
        {
            List<IPropertyEntry> res = new List<IPropertyEntry>();
            List<Edge> edges = new List<Edge>(curves.Select(c => (c as IGeoObject).Owner as Edge));
            DirectMenuEntry makeCurves = new DirectMenuEntry("MenuId.EdgesToCurves"); // too bad, no icon yet, 
            makeCurves.ExecuteMenu = (frame) =>
            {
                GeoObjectList allEdgesAsCurves = new GeoObjectList(curves.Select(c => (c as IGeoObject).Clone())); // need to clone, since the curves ARE the actual edges!
                Style stl = frame.Project.StyleList.GetDefault(Style.EDefaultFor.Curves);
                if (stl != null)
                {
                    foreach (IGeoObject go in allEdgesAsCurves) go.SetNamedAttribute("Style", stl);
                }
                frame.Project.GetActiveModel().Add(allEdgesAsCurves);
                ComposeModellingEntries(allEdgesAsCurves, frame.ActiveView, null, false, false); // no parents, replace selection
                return true;
            };
            makeCurves.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected) feedback.FrontFaces.AddRange(curves.OfType<IGeoObject>());
                feedback.Refresh();
                return true;
            };
            res.Add(makeCurves);
            res.AddIfNotNull(GetExtendTangentiallyEntry(edges));
            DirectMenuEntry makeFillet = new DirectMenuEntry("MenuId.Fillet"); // too bad, no icon yet,
            makeFillet.ExecuteMenu = (frame) =>
            {
                frame.SetAction(new RoundEdgesAction(edges));
                return true;
            };
            makeFillet.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected) feedback.FrontFaces.AddRange(curves.OfType<IGeoObject>());
                feedback.Refresh();
                return true;
            };
            res.Add(makeFillet);


            DirectMenuEntry makeChamfer = new DirectMenuEntry("MenuId.Chamfer");
            makeChamfer.ExecuteMenu = (frame) =>
            {
                cadFrame.SetAction(new ChamferEdgesAction(edges));
                return true;
            };
            makeChamfer.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected) feedback.ShadowFaces.AddRange(curves.OfType<IGeoObject>());
                feedback.Refresh();
                return true;
            };
            res.Add(makeChamfer);

            return res.ToArray();
        }

        private IPropertyEntry[] GetCurvesProperties(List<ICurve> curves, IView vw)
        {
            List<IPropertyEntry> res = new List<IPropertyEntry>();
            if (curves.Count > 1)
            {   // here we work with the original curves. MakePath in GetMakepath needs them to remove them properly from the model, when a path is created
                if (CanMakePath(curves)) res.Add(GetMakePath(vw, curves));
            }

            res.Add(ModifyMenu(curves.OfType<IGeoObject>()));

            MultiObjectsProperties mop = new MultiObjectsProperties(cadFrame, new GeoObjectList(curves.OfType<IGeoObject>()));
            res.Add(mop.attributeProperties);
            // check the condition to make a ruled solid:
            // two closed curves not in the same plane
            // we may not use the curves direct, because adding them to a path would remove them from the model
            for (int i = 0; i < curves.Count; i++) curves[i] = curves[i].Clone();
            if (curves.Count < 100) // Path.FromSegments is quite slow for many curves
            {
                List<Path> paths = [];
                try
                {
                    paths = Path.FromSegments(curves);
                }
                catch (Exception ex)
                {   // sometimes throws an exception, because some curves cannot be modified (set startpoint) 

                }
                // if we have two paths which are flat but not in the same plane, we could make a ruled solid directly
                // if we need more user control, e.g. specifying synchronous points on each path, we woould need a more
                // sophisticated action
                if (paths.Count == 2 && paths[0].GetPlanarState() == PlanarState.Planar && paths[1].GetPlanarState() == PlanarState.Planar)
                {
                    if (!Precision.IsEqual(paths[0].GetPlane(), paths[1].GetPlane()) && paths[0].IsClosed && paths[1].IsClosed)
                    {
                        try
                        {
                            DirectMenuEntry makeRuledSolid = new DirectMenuEntry("MenuId.Constr.Solid.RuledSolid");
                            makeRuledSolid.IsSelected = (selected, frame) =>
                            {
                                feedback.Clear();
                                Solid sld = Make3D.MakeRuledSolid(paths[0], paths[1], cadFrame.Project);
                                if (selected && sld != null) feedback.FrontFaces.Add(sld);
                                feedback.Refresh();
                                return true;
                            };
                            makeRuledSolid.ExecuteMenu = (frame) =>
                            {
                                Solid sld = Make3D.MakeRuledSolid(paths[0], paths[1], cadFrame.Project);
                                if (sld != null)
                                {
                                    frame.Project.GetActiveModel().Add(sld);
                                    Clear(); // clear the control center menu
                                    ComposeModellingEntries(new GeoObjectList(sld), frame.ActiveView, null, false, false); // show the resulting solid in the controlcenter

                                }
                                return true;
                            };
                            res.Add(makeRuledSolid);
                        }
                        catch (NotImplementedException) { }
                    }
                }
                if (paths.Count == 1 && paths[0].IsClosed && paths[0].GetPlanarState() == PlanarState.Planar)
                {
                    res.AddRange(GetPlanarPathProperties(paths[0], vw, true));
                }
                if (paths.Count > 1 && Curves.GetCommonPlane(paths.Cast<ICurve>().ToList(), out Plane plane))
                {
                    if (Precision.SameNotOppositeDirection(vw.Projection.DrawingPlane.Normal, -plane.Normal))
                    {   // when the plane is parallel and opposite oriented to the drawing plane, we want it to be reversed.
                        plane.Reverse();
                    }
                    List<Border> bdrs = paths.Where(p => p.IsClosed).Select(p => new Border(p.GetProjectedCurve(plane))).OrderBy(b => -b.Area).ToList();
                    for (int i = 0; i < bdrs.Count; ++i)
                    {
                        int capturedI = i;
                        {
                            DirectMenuEntry extrude = new DirectMenuEntry("MenuId.Constr.Solid.FaceExtrude"); // too bad, no icon yet, would be 159
                            extrude.IsSelected = (selected, frame) =>
                            {
                                feedback.Clear();
                                if (selected)
                                {
                                    Face fc = Face.MakeFace(new PlaneSurface(plane), new SimpleShape(bdrs[capturedI]));
                                    if (fc == null) return false;
                                    feedback.ShadowFaces.Add(fc);
                                }
                                feedback.Refresh();

                                return true;
                            };
                            extrude.ExecuteMenu = (frame) =>
                            {
                                Face fc = Face.MakeFace(new PlaneSurface(plane), new SimpleShape(bdrs[capturedI]));
                                if (fc == null) return false;
                                frame.SetAction(new ExtrudeFacesAction([fc]));
                                return true;
                            };
                            res.Add(extrude);
                            DirectMenuEntry rotate = new DirectMenuEntry("MenuId.Constr.Solid.FaceRotate"); // too bad, no icon yet, would be 160
                            rotate.IsSelected = (selected, frame) =>
                            {
                                feedback.Clear();
                                if (selected)
                                {
                                    Face fc = Face.MakeFace(new PlaneSurface(plane), new SimpleShape(bdrs[capturedI]));
                                    if (fc == null) return false;
                                    feedback.ShadowFaces.Add(fc);
                                }
                                feedback.Refresh();

                                return true;
                            };
                            rotate.ExecuteMenu = (frame) =>
                            {
                                Face fc = Face.MakeFace(new PlaneSurface(plane), new SimpleShape(bdrs[capturedI]));
                                if (fc == null) return false;
                                frame.SetAction(new RotateFacesAction([fc]));
                                return true;
                            };
                            res.Add(rotate);

                            DirectMenuEntry helixExtrudeFace = new DirectMenuEntry("MenuId.HelicalExtrude");
                            helixExtrudeFace.ExecuteMenu = (frame) =>
                            {
                                Face fc = Face.MakeFace(new PlaneSurface(plane), new SimpleShape(bdrs[capturedI]));
                                if (fc == null) return false;
                                cadFrame.SetAction(new HelicalExtrudeAction(fc));
                                return true;
                            };
                            helixExtrudeFace.IsSelected = (selected, frame) =>
                            {
                                feedback.Clear();
                                if (selected)
                                {
                                    Face fc = Face.MakeFace(new PlaneSurface(plane), new SimpleShape(bdrs[capturedI]));
                                    if (fc == null) return false;
                                    feedback.ShadowFaces.Add(fc);
                                }
                                feedback.Refresh();
                                return true;
                            };
                            res.Add(helixExtrudeFace);

                        }
                        if (bdrs.Count > 0)
                        {
                            CompoundShape original = new CompoundShape(new SimpleShape(bdrs[i])); // the original, to check for differences
                            CompoundShape currentDiff = original.Clone();
                            CompoundShape currentInts = original.Clone();
                            for (int j = 0; j < bdrs.Count; j++)
                            {
                                if (i != j)
                                {
                                    currentDiff = CompoundShape.Difference(currentDiff, new CompoundShape(new SimpleShape(bdrs[j])));
                                    CompoundShape cs = CompoundShape.Intersection(currentInts, new CompoundShape(new SimpleShape(bdrs[j])));
                                    if (!cs.Empty) currentInts = cs;
                                }
                            }
                            if (original.Area > currentDiff.Area + Precision.eps)
                            {
                                foreach (SimpleShape simpleShape in currentDiff.SimpleShapes)
                                {
                                    SimpleShape forFace = simpleShape.Clone();
                                    DirectMenuEntry extrude = new DirectMenuEntry("MenuId.Constr.Solid.FaceExtrude"); // too bad, no icon yet, would be 159
                                    extrude.IsSelected = (selected, frame) =>
                                    {
                                        feedback.Clear();
                                        if (selected)
                                        {
                                            Face fc = Face.MakeFace(new PlaneSurface(plane), forFace);
                                            if (fc == null) return false;
                                            feedback.ShadowFaces.Add(fc);
                                        }
                                        feedback.Refresh();

                                        return true;
                                    };
                                    extrude.ExecuteMenu = (frame) =>
                                    {
                                        Face fc = Face.MakeFace(new PlaneSurface(plane), forFace);
                                        if (fc == null) return false;
                                        frame.SetAction(new ExtrudeFacesAction([fc]));
                                        return true;
                                    };
                                    res.Add(extrude);
                                    DirectMenuEntry rotate = new DirectMenuEntry("MenuId.Constr.Solid.FaceRotate"); // too bad, no icon yet, would be 160
                                    rotate.IsSelected = (selected, frame) =>
                                    {
                                        feedback.Clear();
                                        if (selected)
                                        {
                                            Face fc = Face.MakeFace(new PlaneSurface(plane), forFace);
                                            if (fc == null) return false;
                                            feedback.ShadowFaces.Add(fc);
                                        }
                                        feedback.Refresh();

                                        return true;
                                    };
                                    rotate.ExecuteMenu = (frame) =>
                                    {
                                        Face fc = Face.MakeFace(new PlaneSurface(plane), forFace);
                                        if (fc == null) return false;
                                        frame.SetAction(new RotateFacesAction([fc]));
                                        return true;
                                    };
                                    res.Add(rotate);

                                    DirectMenuEntry helixExtrudeFace = new DirectMenuEntry("MenuId.HelicalExtrude");
                                    helixExtrudeFace.ExecuteMenu = (frame) =>
                                    {
                                        Face fc = Face.MakeFace(new PlaneSurface(plane), new SimpleShape(bdrs[capturedI]));
                                        if (fc == null) return false;
                                        cadFrame.SetAction(new HelicalExtrudeAction(fc));
                                        return true;
                                    };
                                    helixExtrudeFace.IsSelected = (selected, frame) =>
                                    {
                                        feedback.Clear();
                                        if (selected)
                                        {
                                            Face fc = Face.MakeFace(new PlaneSurface(plane), new SimpleShape(bdrs[capturedI]));
                                            if (fc == null) return false;
                                            feedback.ShadowFaces.Add(fc);
                                        }
                                        feedback.Refresh();
                                        return true;
                                    };
                                    res.Add(helixExtrudeFace);


                                }
                            }
                        }
                    }
                }
            }
            return res.ToArray();
        }

        private List<IPropertyEntry> GetPlanarPathProperties(Path path, IView vw, bool addExtrude)
        {
            List<IPropertyEntry> res = new List<IPropertyEntry>();
            Plane pln = Plane.XYPlane;
            Path2D path2D = null;
            if (path.GetPlanarState() == PlanarState.Planar)
            {
                pln = path.GetPlane();
                if (Precision.SameNotOppositeDirection(vw.Projection.DrawingPlane.Normal, -pln.Normal))
                {   // when the plane is parallel and opposite oriented to the drawing plane, we want it to be reversed.
                    pln.Reverse();
                }
                path2D = path.GetProjectedCurve(pln) as Path2D;
            }
            Face fc = null;
            if (path2D != null && path2D.IsClosed)
            {
                Border bdr = new Border((path2D.Clone() as Path2D).SubCurves); // clonning, because Border may reverse the direction and path2D is used below
                fc = Face.MakeFace(new PlaneSurface(pln), new SimpleShape(bdr));
            }
            if (fc != null && addExtrude)
            {
                DirectMenuEntry extrude = new DirectMenuEntry("MenuId.Constr.Solid.FaceExtrude"); // too bad, no icon yet, would be 159
                extrude.ExecuteMenu = (frame) =>
                {
                    frame.SetAction(new ExtrudeFacesAction([fc]));
                    return true;
                };
                res.Add(extrude);
                DirectMenuEntry rotate = new DirectMenuEntry("MenuId.Constr.Solid.FaceRotate"); // too bad, no icon yet, would be 160
                rotate.ExecuteMenu = (frame) =>
                {
                    frame.SetAction(new RotateFacesAction([fc]));
                    return true;
                };
                res.Add(rotate);
                DirectMenuEntry helixExtrudeFace = new DirectMenuEntry("MenuId.HelicalExtrude");
                helixExtrudeFace.ExecuteMenu = (frame) =>
                {
                    cadFrame.SetAction(new HelicalExtrudeAction(fc));
                    return true;
                };
                helixExtrudeFace.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected)
                    {
                        feedback.ShadowFaces.Add(fc);
                    }
                    feedback.Refresh();
                    return true;
                };
                res.Add(helixExtrudeFace);

            }

            if (path2D != null)
            {
                GeoPoint2D cnt = Symmetry2D.FindSymmetryAxes2D(path2D, out List<GeoVector2D> axes);
                BoundingRect ext = path2D.GetExtent();
                List<DirectMenuEntry> symmEntries = new List<DirectMenuEntry>();
                foreach (GeoVector2D axis in axes)
                {
                    GeoPoint2DWithParameter[] ips = path2D.Intersect(cnt - ext.Size * axis, cnt + ext.Size * axis);
                    List<GeoPoint2DWithParameter> lips = new List<GeoPoint2DWithParameter>();
                    for (int i = 0; i < ips.Length; i++)
                    {
                        if (ips[i].par1 < 0.0 || ips[i].par1 > 1.0 || ips[i].par2 < 0.0 || ips[i].par2 > 1.0) continue;
                        if (lips.Count > 0 && Precision.IsEqual(ips[i].p, lips.Last().p)) continue;
                        lips.Add(ips[i]);
                    }
                    if (lips.Count == 2)
                    {
                        Path2D part = path2D.Clone().Trim(lips[0].par1, lips[1].par1) as Path2D;
                        if (part != null)
                        {
                            part.Append(new Line2D(part.EndPoint, part.StartPoint));
                            IGeoObject part3D = part.MakeGeoObject(pln);
                            if (part3D is Path)
                            {
                                DirectMenuEntry symm = new DirectMenuEntry("MenuId.BodyOfRevolution");
                                symm.IsSelected = (selected, frame) =>
                                {
                                    feedback.Clear();
                                    if (selected)
                                    {
                                        IGeoObject revolution = Make3D.Rotate(part3D, new Axis(pln.ToGlobal(cnt), pln.ToGlobal(axis)), Math.PI * 2, 0.0, cadFrame.Project);
                                        if (revolution != null) feedback.ShadowFaces.Add(revolution);
                                    }
                                    feedback.Refresh();
                                    return true;
                                };
                                symm.ExecuteMenu = (frame) =>
                                {
                                    IGeoObject revolution = Make3D.Rotate(part3D, new Axis(pln.ToGlobal(cnt), pln.ToGlobal(axis)), Math.PI * 2, 0.0, cadFrame.Project);
                                    if (revolution is Solid sld)
                                    {
                                        vw.Model.Add(sld);
                                        ComposeModellingEntries(new GeoObjectList(sld), vw, null);
                                    }
                                    return true;
                                };
                                symmEntries.Add(symm);
                            }
                        }
                    }
                }
                if (symmEntries.Count > 0)
                {
                    if (symmEntries.Count < 5) res.AddRange(symmEntries);
                    else
                    {
                        SelectEntry rotationEntries = new SelectEntry("MenuId.BodyOfRevolution");
                        foreach (DirectMenuEntry de in symmEntries) rotationEntries.Add(de);
                        res.Add(rotationEntries);
                        rotationEntries.Label = StringTable.GetFormattedString("MenuId.BodyOfRevolution.Count", symmEntries.Count);
                        rotationEntries.IsSelected = (selected, frame) =>
                        {
                            feedback.Clear();
                            if (selected)
                            {
                                feedback.FrontFaces.Add(fc);
                            }
                            feedback.Refresh();

                            return true;
                        };
                    }
                }
            }
            return res;
        }
        /// <summary>
        /// Empty the modelling tab page, leave only the title
        /// </summary>
        private void Clear()
        {
            IPropertyEntry? pe = FirstLevelEntryOf(FocusedEntry);
            if (pe != null && subEntries.Contains(pe)) resourceIdOfLastSelectedCategory = pe.ResourceId; // resource id of what is currently selected before clearing the selection

            IPropertyPage pp = propertyPage;
            if (pp != null)
            {
                subEntries.Clear();
                ShowEntries(pp); // only the permanent entries are left on the page, the selected entry is unselected there
            }
            // the selection is gone: without this, a later Ctrl+click would add to the stale objects, and the MCP server
            // would still report them (they may have been removed from the model, see OnObjectRemoved)
            currentlySelected.Clear();
            selectedSameSurfaceBudies.Clear();
            lastClickPickArea = null;
            lastClickObjects = new List<IGeoObject>();
            ++selectionVersion;
            shownPathCurve = (null, -1, GeoPoint.Invalid, null, 0);
            activeHotspots.Clear();
            feedback.hotSpots.Clear();
            feedback.Clear();
            feedback.Refresh();
        }


        private IPropertyEntry GetCurveProperties(IView vw, ICurve curve, bool suppresRuledSolid)
        {
            SelectEntry curveMenus = new SelectEntry("MenuId.CurveMenus", true);
            curveMenus.Targets = SelectionTargets.For(new IGeoObject[] { curve as IGeoObject });
            curveMenus.LabelText = (curve as IGeoObject).Description;
            curveMenus.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected)
                {   // a single curve is shown as thick yellow line, like a single edge. The thick clone is made here,
                    // not in advance, so it reflects changes made to the curve in its properties
                    feedback.ShadowFaces.AddRange(Helper.ThickCurvesFromCurves(new ICurve[] { curve }));
                }
                feedback.Refresh();

                return true;
            };
            if ((curve as IGeoObject).Owner is Model)
            {
                SelectEntry modifyMenu = ModifyMenu(new IGeoObject[] { curve as IGeoObject });
                curveMenus.Add(modifyMenu);
                IPropertyEntry curveProperties = (curve as IGeoObject).GetShowProperties(cadFrame);
                curveProperties.Label = StringTable.GetString("Object.Properties", StringTable.Category.label);
                if (curveProperties is IDisplayHotSpots dh) dh.HotspotChangedEvent += HotspotChanged;
                if (curve is Path || curve is Polyline || curve is Line || curve is Ellipse)
                {   // lines and arcs only have entries, when they are connected with other curves
                    List<IPropertyEntry> pathEntries = GetPathModificationProperties((IGeoObject)curve, vw);
                    curveMenus.Add(pathEntries);
                    if (curveProperties is ShowPropertyPath showPropertyPath) showPropertyPath.VertexModifiedEvent += p => UpdatePathEntries(p, pathEntries);
                    if (curveProperties is ShowPropertyPolyline showPropertyPolyline)
                    {   // a modified polyline becomes a path
                        showPropertyPolyline.ReplaceByPath = PathTarget.ReplaceByPath;
                        showPropertyPolyline.ReplacedByPathEvent += (p, vertexIndex) => ShowReplacingPath(p, vertexIndex, vw);
                    }
                }
                curveMenus.Add(curveProperties);
            }
            if (curve.IsClosed && curve.GetPlanarState() == PlanarState.Planar)
            {
                Plane plane = curve.GetPlane(); // this is arbitrary, but often this is the drawing plane
                if (Precision.SameNotOppositeDirection(vw.Projection.DrawingPlane.Normal, -plane.Normal))
                {   // when the plane is parallel and opposite oriented to the drawing plane, we want it to be reversed.
                    plane.Reverse();
                }
                Face fc = null;
                ICurve2D curve2d = curve.GetProjectedCurve(plane);
                ICurve2D[] parts;
                if (curve2d is Path2D path2d && path2d.IsClosed)
                {
                    parts = path2d.SubCurves;
                } 
                else if (curve2d is Polyline2D poly && poly.IsClosed)
                {
                    parts = poly.GetSubCurves();
                }
                else
                {
                    parts = curve2d.Split(0.5);
                }
                fc = Face.MakeFace(new PlaneSurface(plane), new SimpleShape(new Border(parts)));
                if (fc != null)
                {
                    DirectMenuEntry extrude = new DirectMenuEntry("MenuId.Constr.Solid.FaceExtrude"); // too bad, no icon yet, would be 159
                    extrude.ExecuteMenu = (frame) =>
                    {
                        ExtrudeFacesAction action = new ExtrudeFacesAction([fc]);
                        action.ActionDoneEvent += (ConstructAction ca, bool success) =>
                        {   // remove the curve from which the extrusion was made
                            if (success)
                            {
                                cadFrame.ActiveView.Model.Remove(curve as IGeoObject);
                            }
                        };
                        frame.SetAction(action);
                        return true;
                    };
                    extrude.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected) feedback.ShadowFaces.Add(fc);
                        feedback.Refresh();
                        return true;
                    };
                    curveMenus.Add(extrude);
                    DirectMenuEntry rotate = new DirectMenuEntry("MenuId.Constr.Solid.FaceRotate"); // too bad, no icon yet, would be 160
                    rotate.ExecuteMenu = (frame) =>
                    {
                        RotateFacesAction action = new RotateFacesAction([fc]);
                        action.ActionDoneEvent += (ConstructAction ca, bool success) =>
                        {   // remove the curve from which the rotation was made
                            if (success)
                            {
                                cadFrame.ActiveView.Model.Remove(curve as IGeoObject);
                            }
                        };
                        frame.SetAction(action);
                        return true;
                    };
                    rotate.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected) feedback.ShadowFaces.Add(fc);
                        feedback.Refresh();
                        return true;
                    };
                    curveMenus.Add(rotate);

                    DirectMenuEntry helixExtrudeFace = new DirectMenuEntry("MenuId.HelicalExtrude");
                    helixExtrudeFace.ExecuteMenu = (frame) =>
                    {
                        cadFrame.SetAction(new HelicalExtrudeAction(fc));
                        return true;
                    };
                    helixExtrudeFace.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected)
                        {
                            feedback.ShadowFaces.Add(fc);
                        }
                        feedback.Refresh();
                        return true;
                    };
                    curveMenus.Add(helixExtrudeFace);

                }
                if (!suppresRuledSolid)
                {
                    DirectMenuEntry ruled = new DirectMenuEntry("MenuId.Constr.Solid.RuledSolid"); // too bad, no icon yet, would be 161
                    ruled.ExecuteMenu = (frame) =>
                    {
                        Constr3DRuledSolid action = new Constr3DRuledSolid(new GeoObjectList(curve as IGeoObject), frame);
                        action.ActionDoneEvent += (ConstructAction ca, bool success) =>
                        {   // remove the curve from which the extrusion was made
                            if (success)
                            {
                                cadFrame.ActiveView.Model.Remove(curve as IGeoObject);
                            }
                        };
                        frame.SetAction(action);
                        return true;
                    };
                    curveMenus.Add(ruled);
                }
            }
            if (curve is Ellipse elli && elli.IsCircle)
            {
                DirectMenuEntry toSphere = new DirectMenuEntry("MenuId.CircleToSphere");
                toSphere.ExecuteMenu = (frame) =>
                {
                    Solid sphere = Make3D.MakeSphere(elli.Center, elli.MajorRadius);
                    if ((sphere != null))
                    {
                        cadFrame.Project.StyleList.GetDefault(Style.EDefaultFor.Solids)?.Apply(sphere);
                        vw.Model.Add(sphere); // add the sphere to the model 
                        ComposeModellingEntries(new GeoObjectList(sphere), frame.ActiveView, null); // and show it in the control center
                    }
                    return true;
                };
                toSphere.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected) feedback.ShadowFaces.Add(Make3D.MakeSphere(elli.Center, elli.MajorRadius));
                    feedback.Refresh();
                    return true;
                };
                curveMenus.Add(toSphere);
            }
            if (curve is Path path) curveMenus.Add(GetPlanarPathProperties(path, vw, false));
            else if (curve is Polyline polyline && polyline.ToPath() is Path polylinePath) curveMenus.Add(GetPlanarPathProperties(polylinePath, vw, false));
            return curveMenus;
        }

        private (IGeoObject? path, int index, GeoPoint touchingPoint) modifiedPathCurve = (null, -1, GeoPoint.Invalid); // the clicked curve of a path or polyline, which has just been modified
        private (IGeoObject? path, int index, GeoPoint touchingPoint, IView? view, int curveCount) shownPathCurve = (null, -1, GeoPoint.Invalid, null, 0); // the curve of a path, whose modification entries are shown

        /// <summary>
        /// The path has changed: shows the entries for the same curve of the path with the new values.
        /// </summary>
        private void ShowModifiedPath(IGeoObject path, int index, GeoPoint touchingPoint, IView vw)
        {
            modifiedPathCurve = (path, index, touchingPoint);
            try
            {
                ComposeModellingEntries(new GeoObjectList(path), vw, null);
            }
            finally
            {
                modifiedPathCurve = (null, -1, GeoPoint.Invalid);
            }
        }

        /// <summary>
        /// The number of curves of the path has changed: shows the entries for the curve, which is closest to the point
        /// </summary>
        private void ShowModifiedPath(IGeoObject path, GeoPoint closeTo, IView vw)
        {
            int index = PathTarget.Create(path, vw)?.CreateParametricPath() is ParametricPath current && closeTo.IsValid ? PathFeedback.ClosestCurve(current, closeTo) : -1;
            ShowModifiedPath(path, index, closeTo, vw);
        }

        /// <summary>
        /// Undo and redo change the geometry of a path, but keep the object and hence the selection: update the values in the entries.
        /// If a polyline has been replaced by a path (or vice versa), the new object is shown.
        /// </summary>
        private void UpdatePathEntriesAfterUndo()
        {
            (IGeoObject? path, int index, GeoPoint touchingPoint, IView? vw, int curveCount) = shownPathCurve;
            if (path != null) path = PathTarget.Current(path);
            else if (currentlySelected.Any(go => PathTarget.Current(go) != go))
            {   // not selected by a single click
                ComposeModellingEntries(new GeoObjectList(currentlySelected.Select(PathTarget.Current)), cadFrame.ActiveView, null);
                return;
            }
            if (path == null || vw == null || !(path.Owner is Model)) return;
            // the index has no meaning, when curves have been inserted or removed
            if (PathTarget.Create(path, vw)?.CreateParametricPath() is ParametricPath current && current.Count != curveCount) ShowModifiedPath(path, touchingPoint, vw);
            else ShowModifiedPath(path, index, touchingPoint, vw);
        }

        /// <summary>
        /// A vertex of the path has been moved: update the values in the existing entries. The entries are not replaced, because
        /// this is called while the user works with the coordinates of the vertices in the same list.
        /// </summary>
        private void UpdatePathEntries(Path path, List<IPropertyEntry> entries)
        {
            (IGeoObject? shownPath, int index, GeoPoint touchingPoint, IView? vw, _) = shownPathCurve;
            if (shownPath != path || vw == null) return;
            PickArea? savedPickArea = lastClickPickArea;
            List<IPropertyEntry> updated;
            try
            {
                lastClickPickArea = null; // the curve might no longer be there
                modifiedPathCurve = (path, index, touchingPoint);
                updated = GetPathModificationProperties(path, vw);
            }
            finally
            {
                lastClickPickArea = savedPickArea;
                modifiedPathCurve = (null, -1, GeoPoint.Invalid);
            }
            foreach (IGrouping<string, DirectMenuEntry> sameKind in entries.OfType<DirectMenuEntry>().GroupBy(e => e.ResourceId))
            {
                foreach ((DirectMenuEntry entry, DirectMenuEntry update) in sameKind.Zip(updated.OfType<DirectMenuEntry>().Where(e => e.ResourceId == sameKind.Key)))
                {
                    entry.LabelText = update.LabelText;
                    entry.IsSelected = update.IsSelected;
                    entry.ExecuteMenu = update.ExecuteMenu;
                    propertyPage?.Refresh(entry);
                }
            }
        }

        /// <summary>
        /// A vertex of a polyline has been modified in its properties and the polyline has been replaced by a path: shows the entries of this path.
        /// The properties stay open and the vertex stays selected.
        /// </summary>
        private void ShowReplacingPath(Path path, int vertexIndex, IView vw)
        {
            void Show()
            {
                if (!(path.Owner is Model) || !(cadFrame.ActiveAction is SelectAction)) return;
                IPropertyEntry? selected = propertyPage?.GetCurrentSelection();
                bool selectVertex = selected is GeoPointProperty;
                // the user may already have selected the next vertex
                if (selected is GeoPointProperty vertex && vertex.UserData.ContainsData("Index")) vertexIndex = (int)vertex.UserData["Index"];
                (IGeoObject? shownPath, int index, GeoPoint touchingPoint, _, int curveCount) = shownPathCurve;
                if (shownPath != null && PathTarget.Current(shownPath) == path)
                {   // the index has no meaning, when it refers to the polyline together with the curves connected to it
                    if (path.CurveCount != curveCount) ShowModifiedPath(path, touchingPoint, vw);
                    else ShowModifiedPath(path, index, touchingPoint, vw);
                }
                else ComposeModellingEntries(new GeoObjectList(currentlySelected.Select(PathTarget.Current)), vw, null);
                if (propertyPage == null) return;
                foreach (IPropertyEntry entry in subEntries.ToArray())
                {
                    ShowPropertyPath? properties = entry.SubItems.OfType<ShowPropertyPath>().FirstOrDefault(p => ((IGeoObjectShowProperty)p).GetGeoObject() == path);
                    if (properties == null) continue;
                    propertyPage.OpenSubEntries(entry, true);
                    propertyPage.OpenSubEntries(properties, true);
                    IPropertyEntry? toSelect = properties.SubItems.OfType<GeoPointProperty>().ElementAtOrDefault(vertexIndex);
                    if (selectVertex && toSelect != null) propertyPage.SelectEntry(toSelect);
                }
            }
            // not immediately, because the property page is just processing the end of the modification
            if (System.Threading.SynchronizationContext.Current is System.Threading.SynchronizationContext context) context.Post(_ => Show(), null);
            else Show();
        }

        /// <summary>
        /// The entries to modify distances, radii, angles and corners of a path or polyline. Which entries are offered depends on the single curve of the path, which was clicked.
        /// A single selected line, arc or polyline, which is connected with other curves to an unambiguous path, is handled like this path.
        /// </summary>
        private List<IPropertyEntry> GetPathModificationProperties(IGeoObject path, IView vw)
        {
            List<IPropertyEntry> res = new List<IPropertyEntry>();
            int index = -1;
            GeoPoint touchingPoint = GeoPoint.Invalid;
            if (lastClickPickArea == null && modifiedPathCurve.path != path) return res; // not a single click
            PathTarget? target = PathTarget.Create(path, currentlySelected.Count == 1 ? vw : null);
            if (target == null) return res;
            ParametricPath? parametricPath = target.CreateParametricPath();
            if (parametricPath == null) return res; // straight or unsupported curves
            if (lastClickPickArea != null) index = target.CurveUnderCursor(parametricPath, lastClickPickArea, out touchingPoint);
            else if (modifiedPathCurve.index < parametricPath.Count) (_, index, touchingPoint) = modifiedPathCurve;
            if (index < 0) return res;
            shownPathCurve = (path, index, touchingPoint, vw, parametricPath.Count);

            void AddMenu(string resourceId, string label, System.Action showFeedback, Func<ParametricPath, IFrame, bool> execute)
            {
                DirectMenuEntry entry = new DirectMenuEntry(resourceId);
                entry.LabelText = label;
                entry.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected) showFeedback();
                    feedback.Refresh();
                    return true;
                };
                entry.ExecuteMenu = (frame) =>
                {
                    // the path may have been modified since the entries were created, e.g. by its properties
                    ParametricPath current = target.CreateParametricPath();
                    if (current == null || current.Count != parametricPath.Count) return false;
                    return execute(current, frame);
                };
                res.Add(entry);
            }
            void AddActionEntry(string resourceId, string label, System.Action showFeedback, Func<ParametricPath, ConstructAction?> createAction, System.Action<bool> done)
            {
                AddMenu(resourceId, label, showFeedback, (current, frame) =>
                {
                    ConstructAction? action = createAction(current);
                    if (action == null) return false;
                    action.ActionDoneEvent += (ConstructAction ca, bool success) => done(success);
                    frame.SetAction(action);
                    return true;
                });
            }
            void AddEntry(string resourceId, string label, System.Action showFeedback, Func<ParametricPath, ConstructAction?> createAction)
            {
                AddActionEntry(resourceId, label, showFeedback, createAction, success => ShowModifiedPath(target.GeoObject, index, touchingPoint, vw));
            }
            string Format(double value) => value.ToString("f" + cadFrame.GetIntSetting("Formatting.Coordinate.Digits", 3));

            ParametricPath.Band band = parametricPath.GetBand(index, touchingPoint);
            if (band != null)
            {
                AddEntry("MenuId.Path.BandWidth", StringTable.GetFormattedString("MenuId.Path.BandWidth", Format(band.Width)),
                    () => PathFeedback.AddBand(feedback, parametricPath, band, ParametricPath.DistanceMode.Symmetric, vw),
                    current => current.GetBand(index, touchingPoint) is ParametricPath.Band currentBand ? PathBandAction.Width(target, current, currentBand) : null);
            }
            ParametricPath.Telescope telescope = parametricPath.GetTelescope(index, touchingPoint);
            if (telescope != null)
            {
                string resourceId = telescope.IsBend ? "MenuId.Path.BendAngle" : "MenuId.Path.Telescope";
                AddEntry(resourceId, StringTable.GetFormattedString(resourceId, Format(telescope.IsBend ? telescope.Value * 180 / Math.PI : telescope.Value)),
                    () => PathFeedback.AddTelescope(feedback, parametricPath, telescope, ParametricPath.DistanceMode.MoveSecond, vw),
                    current => current.GetTelescope(index, touchingPoint) is ParametricPath.Telescope currentTelescope ? PathBandAction.Telescope(target, current, currentTelescope) : null);
            }

            ParametricPath.LineAngle lineAngle = parametricPath.GetLineAngle(index, touchingPoint);
            if (lineAngle != null)
            {
                AddEntry("MenuId.Path.LineAngle", StringTable.GetFormattedString("MenuId.Path.LineAngle", Format(lineAngle.Value * 180 / Math.PI)),
                    () => PathFeedback.AddLineAngle(feedback, parametricPath, lineAngle, vw),
                    current => current.GetLineAngle(index, touchingPoint) is ParametricPath.LineAngle currentAngle ? PathBandAction.LineAngle(target, current, currentAngle) : null);
            }

            foreach (ParametricPath.DistanceProposal proposal in parametricPath.GetDistanceProposals(index))
            {
                // only the width of the whole band can reasonably be modified
                if (band != null && band.First.Contains(proposal.First) && band.Second.Contains(proposal.Second) && Math.Abs(proposal.Distance - band.Width) < 1e-3 * band.Width) continue;
                string resourceId = parametricPath.Path.Curve(proposal.First) is Line ? "MenuId.Path.LineDistance"
                    : proposal.ArcDistance == ParametricPath.ArcDistance.Overall ? "MenuId.Path.OverallLength" : "MenuId.Path.CenterDistance";
                AddEntry(resourceId, StringTable.GetFormattedString(resourceId, Format(proposal.Distance)), () =>
                {
                    feedback.FrontFaces.AddRange(PathFeedback.Curves(parametricPath, new[] { proposal.Second }));
                    feedback.BackFaces.AddRange(PathFeedback.Curves(parametricPath, new[] { proposal.First }));
                    feedback.Arrows.AddRange(PathFeedback.DistanceArrow(parametricPath, proposal.First, proposal.Second, proposal.ArcDistance, touchingPoint, vw,
                        proposal.Mode == ParametricPath.DistanceMode.Symmetric ? FeedbackArrow.ArrowFlags.firstRed | FeedbackArrow.ArrowFlags.secondRed : FeedbackArrow.ArrowFlags.secondRed));
                }, current => new PathDistanceAction(target, current, proposal.First, proposal.Second, proposal.ArcDistance, proposal.Mode, touchingPoint));
            }

            if (parametricPath.Path.Curve(index) is Ellipse arc)
            {
                void AddRadiusEntry(string resourceId, int[] arcs, bool keepCenter)
                {
                    AddEntry(resourceId, StringTable.GetFormattedString(resourceId, Format(arc.MajorRadius), arcs.Length), () =>
                    {
                        feedback.FrontFaces.AddRange(PathFeedback.Curves(parametricPath, arcs));
                        feedback.BackFaces.AddRange(PathFeedback.Curves(parametricPath, parametricPath.GetCoupledArcs(arcs)));
                        feedback.Arrows.AddRange(PathFeedback.RadiusArrow(parametricPath, index, vw));
                    }, current => new PathRadiusAction(target, current, arcs, index, keepCenter));
                }
                int[] single = new[] { index };
                bool preferCenter = !parametricPath.IsCorner(index); // e.g. a slotted hole: the most probable modification comes first
                bool fixedCurves = parametricPath.CanModifyRadius(single, false, out bool centerMoves);
                bool fixedCenter = parametricPath.CanModifyRadius(single, true, out _);
                // when the center doesn't move in both cases (e.g. a cove), there is no difference
                if (fixedCurves && fixedCenter && !centerMoves) fixedCurves = false;
                bool ambiguous = fixedCurves && fixedCenter;
                foreach (bool keepCenter in new[] { preferCenter, !preferCenter })
                {
                    if (keepCenter ? !fixedCenter : !fixedCurves) continue;
                    AddRadiusEntry(!ambiguous ? "MenuId.Path.Radius" : keepCenter ? "MenuId.Path.RadiusFixedCenter" : "MenuId.Path.RadiusFixedCurves", single, keepCenter);
                }
                int[] sameRadius = parametricPath.GetArcsWithSameRadius(index);
                if (sameRadius.Length > 1)
                {
                    if (parametricPath.CanModifyRadius(sameRadius, preferCenter, out _)) AddRadiusEntry("MenuId.Path.SameRadii", sameRadius, preferCenter);
                    else if (parametricPath.CanModifyRadius(sameRadius, !preferCenter, out _)) AddRadiusEntry("MenuId.Path.SameRadii", sameRadius, !preferCenter);
                }
            }

            void AddCornerEntry(string resourceId, int[] corners, bool round)
            {
                // when a single corner is modified, the new arc or line is closest to it. Must be evaluated here, because the action modifies the path
                GeoPoint closeTo = corners.Length == 1 ? parametricPath.GetCornerPoint(corners[0]) : touchingPoint;
                AddActionEntry(resourceId, StringTable.GetFormattedString(resourceId, corners.Length),
                    () => feedback.FrontFaces.AddRange(PathFeedback.CornerMarks(parametricPath, corners, vw)),
                    current => new PathCornerAction(target, current, corners, round),
                    success => ShowModifiedPath(target.GeoObject, closeTo, vw));
            }
            int corner = parametricPath.GetClosestCorner(index, touchingPoint);
            int[] allCorners = parametricPath.GetCorners();
            if (corner >= 0)
            {
                AddCornerEntry("MenuId.Path.RoundCorner", new[] { corner }, true);
                AddCornerEntry("MenuId.Path.ChamferCorner", new[] { corner }, false);
                if (allCorners.Length > 1)
                {
                    AddCornerEntry("MenuId.Path.RoundAllCorners", allCorners, true);
                    AddCornerEntry("MenuId.Path.ChamferAllCorners", allCorners, false);
                }
            }

            void AddRemoveEntry(string resourceId, string label, int[] curves)
            {
                AddMenu(resourceId, label, () => feedback.FrontFaces.AddRange(PathFeedback.Curves(parametricPath, curves)), (current, frame) =>
                {
                    Path result = current.RemoveCurves(curves);
                    if (result == null) return false;
                    target.Apply(result, frame.Project);
                    ShowModifiedPath(target.GeoObject, touchingPoint, vw);
                    return true;
                });
            }
            int[] removable = parametricPath.GetRemovableCurves(index);
            if (removable.Length > 0)
            {
                bool isArc = parametricPath.Path.Curve(index) is Ellipse;
                string removeId = isArc ? "MenuId.Path.RemoveRounding" : "MenuId.Path.RemoveChamfer";
                AddRemoveEntry(removeId, StringTable.GetString(removeId), removable);
                int[] sameKind = parametricPath.GetSameRemovableCurves(index, out int number);
                if (number > 1 && parametricPath.RemoveCurves(sameKind) != null)
                {
                    removeId = isArc ? "MenuId.Path.RemoveSameRoundings" : "MenuId.Path.RemoveSameChamfers";
                    AddRemoveEntry(removeId, StringTable.GetFormattedString(removeId, number, Format(parametricPath.Path.Curve(index) is Ellipse e ? e.MajorRadius : parametricPath.Path.Curve(index).Length)), sameKind);
                }
            }

            if (Enumerable.Range(0, parametricPath.Count).Any(i => !double.IsNaN(parametricPath.GetDistance(i, index))))
            {   // the other curve is selected in the action
                AddEntry("MenuId.Path.DistanceTo", StringTable.GetString("MenuId.Path.DistanceTo"),
                    () => feedback.FrontFaces.AddRange(PathFeedback.Curves(parametricPath, new[] { index })),
                    current => new PathDistanceAction(target, current, -1, index, ParametricPath.ArcDistance.Centers, ParametricPath.DistanceMode.MoveSecond, touchingPoint));
            }
            return res;
        }

        /// <summary>
        /// Selects the property entry, which edits the value of the provided hotspot, so that the value field shows
        /// the value while the hotspot is dragged. This also deselects the entry of the object, which removes its
        /// highlighting; selecting the object's entry again shows it at its new position.
        /// </summary>
        private void SelectEntryOfHotspot(IHotSpot hotspot)
        {
            if (propertyPage == null || hotspot is not IPropertyEntryHotSpot { PropertyEntry: IPropertyEntry entry }) return;
            // IPropertyEntry.Parent cannot be used to check that the entry is ours: the Avalonia property page sets
            // the Parent of every shown entry to the page itself. Hotspots are only shown for opened entries,
            // so searching the opened entries is sufficient.
            if (!SubItems.Any(sub => sub == entry || ContainsOpenEntry(sub, entry))) return;
            propertyPage.SelectEntry(entry);
            propertyPage.MakeVisible(entry);
        }

        /// <summary>
        /// True, if <paramref name="toFind"/> is a sub entry of <paramref name="fromHere"/>, only searching opened entries
        /// </summary>
        private static bool ContainsOpenEntry(IPropertyEntry fromHere, IPropertyEntry toFind)
        {
            if (!fromHere.IsOpen || !fromHere.Flags.HasFlag(PropertyEntryType.HasSubEntries)) return false;
            foreach (IPropertyEntry sub in fromHere.SubItems)
            {
                if (sub == toFind || ContainsOpenEntry(sub, toFind)) return true;
            }
            return false;
        }

        private void HotspotChanged(IHotSpot sender, HotspotChangeMode mode)
        {
            switch (mode)
            {
                case HotspotChangeMode.Visible:
                    activeHotspots.Add(sender);
                    break;
                case HotspotChangeMode.Invisible:
                    activeHotspots.Remove(sender);
                    if (selectedHotspot == sender) selectedHotspot = null;
                    break;
                case HotspotChangeMode.Selected:
                    selectedHotspot = sender;
                    break;
                case HotspotChangeMode.Deselected:
                    if (selectedHotspot == sender) selectedHotspot = null;
                    break;
                case HotspotChangeMode.Moved:
                    break;
            }
            feedback.hotSpots = activeHotspots.ToList();
            // the hotspot of the focused property entry is displayed differently
            feedback.selectedHotSpot = selectedHotspot;
            feedback.Refresh();
        }

        private void AddTextProperties(IView vw, Text text)
        {
            SelectEntry textMenus = new SelectEntry("MenuId.TextMenus", true);
            textMenus.Targets = SelectionTargets.For(new IGeoObject[] { text });
            textMenus.LabelText = (text as IGeoObject).Description;
            textMenus.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.Add(text as IGeoObject);
                }
                feedback.Refresh();

                return true;
            };
            if ((text as IGeoObject).Owner is Model)
            {
                SelectEntry modifyMenu = ModifyMenu(new IGeoObject[] { text });
                textMenus.Add(modifyMenu);
                IPropertyEntry textProperties = (text as IGeoObject).GetShowProperties(cadFrame);
                textProperties.Label = StringTable.GetString("Object.Properties", StringTable.Category.label);
                textMenus.Add(textProperties);
            }
            DirectMenuEntry extrude = new DirectMenuEntry("MenuId.Constr.Solid.FaceExtrude"); // too bad, no icon yet, would be 159
            extrude.ExecuteMenu = (frame) =>
            {
                CompoundShape[] shapes = text.GetShapes();
                List<Face> textFaces = new List<Face>();
                for (int j = 0; j < shapes.Length; j++)
                {
                    for (int k = 0; k < shapes[j].SimpleShapes.Length; k++)
                    {
                        Face fc = Face.MakeFace(new PlaneSurface(Plane.XYPlane), shapes[j].SimpleShapes[k]);
                        fc.Modify(text.GlyphToWorld);
                        textFaces.Add(fc);
                    }
                }

                ExtrudeFacesAction action = new ExtrudeFacesAction(textFaces);
                action.ActionDoneEvent += (ConstructAction ca, bool success) =>
                {   // remove the curve from which the extrusion was made
                    if (success)
                    {
                        cadFrame.ActiveView.Model.Remove(text);
                    }
                };
                frame.SetAction(action);
                return true;
            };
            extrude.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected) feedback.ShadowFaces.Add(text);
                feedback.Refresh();
                return true;
            };
            textMenus.Add(extrude);
            DirectMenuEntry rotate = new DirectMenuEntry("MenuId.Constr.Solid.FaceRotate"); // too bad, no icon yet, would be 160
            rotate.ExecuteMenu = (frame) =>
            {
                CompoundShape[] shapes = text.GetShapes();
                List<Face> textFaces = new List<Face>();
                for (int j = 0; j < shapes.Length; j++)
                {
                    for (int k = 0; k < shapes[j].SimpleShapes.Length; k++)
                    {
                        Face fc = Face.MakeFace(new PlaneSurface(Plane.XYPlane), shapes[j].SimpleShapes[k]);
                        fc.Modify(text.GlyphToWorld);
                        textFaces.Add(fc);
                    }
                }

                RotateFacesAction action = new RotateFacesAction(textFaces);
                action.ActionDoneEvent += (ConstructAction ca, bool success) =>
                {   // remove the text from which the rotation was made
                    if (success)
                    {
                        cadFrame.ActiveView.Model.Remove(text);
                    }
                };
                frame.SetAction(action);
                return true;
            };
            rotate.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected) feedback.ShadowFaces.Add(text);
                feedback.Refresh();
                return true;
            };
            textMenus.Add(rotate);
            subEntries.Add(textMenus);
        }
        /// <summary>
        /// Creates an entry for general modification like move, rotat, reflect for all provided objects
        /// </summary>
        /// <param name="gos"></param>
        /// <returns></returns>
        private SelectEntry ModifyMenu(IEnumerable<IGeoObject> gos)
        {
            SelectEntry modifyMenu = new SelectEntry("MenuId.GeneralModifications");
            GeoObjectList capturedList = new GeoObjectList(gos);
            modifyMenu.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.AddRange(capturedList);
                }
                feedback.Refresh();
                return true;
            };
            MenuWithHandler move = new MenuWithHandler("MenuId.Object.Move");
            move.OnCommand = (e) =>
            {
                if (!AllFreeModelObjects(capturedList)) return true; // never modify parts of other objects
                Clear();
                cadFrame.SetAction(new MoveObjects(capturedList));
                return true;
            };
            MenuWithHandler rotate = new MenuWithHandler("MenuId.Object.Rotate");
            rotate.OnCommand = (e) =>
            {
                if (!AllFreeModelObjects(capturedList)) return true; // never modify parts of other objects
                Clear();
                cadFrame.SetAction(new RotateObjectsAction(capturedList));
                return true;
            };
            MenuWithHandler scale = new MenuWithHandler("MenuId.Object.Scale");
            scale.OnCommand = (e) =>
            {
                if (!AllFreeModelObjects(capturedList)) return true; // never modify parts of other objects
                Clear();
                cadFrame.SetAction(new ScaleObjects(capturedList));
                return true;
            };
            MenuWithHandler reflect = new MenuWithHandler("MenuId.Object.Reflect");
            reflect.OnCommand = (e) =>
            {
                if (!AllFreeModelObjects(capturedList)) return true; // never modify parts of other objects
                Clear();
                cadFrame.SetAction(new ReflectObjectsAction(capturedList));
                return true;
            };
            MenuWithHandler copy = new MenuWithHandler("MenuId.Edit.Copy");
            copy.OnCommand = (e) =>
            {
                cadFrame.UIService.SetClipboardData(capturedList, true);
                return true;
            };
            MenuWithHandler delete = new MenuWithHandler("MenuId.Object.Delete");
            delete.OnCommand = (e) =>
            {
                if (!AllFreeModelObjects(capturedList)) return true; // never remove parts of other objects
                cadFrame.ActiveView.Model.Remove(capturedList);
                Clear();
                return true;
            };
            modifyMenu.Menu = new MenuWithHandler[] { move, rotate, scale, reflect, MenuWithHandler.Separator, copy, delete };
            return modifyMenu;
        }

        private IPropertyEntry GetMakePath(IView vw, List<ICurve> curves)
        {
            List<ICurve> cc = new List<ICurve>(curves); // the captured list of curves for the following lambdas
            DirectMenuEntry mp = new DirectMenuEntry("MenuId.Object.MakePath");
            mp.IsSelected = (selected, frame) =>
            {   // show the selected curves as feedback
                feedback.Clear();
                if (selected)
                {
                    for (int i = 0; i < cc.Count; i++)
                    {
                        feedback.FrontFaces.Add(cc[i] as IGeoObject);
                    }
                }
                vw.Invalidate(PaintBuffer.DrawingAspect.Select, vw.DisplayRectangle);
                return true;
            };
            mp.ExecuteMenu = (frame) =>
            {
                using (frame.Project.Undo.UndoFrame)
                {
                    List<ICurve> useForPathCreation = new List<ICurve>(cc);
                    List<Path> created = Path.FromSegments(useForPathCreation); // all curves used for a path are removed from useForPathCreation
                    for (int i = 0; i < created.Count; i++)
                    {
                        created[i].RemoveShortSegments(0.1);
                    }
                    for (int i = 0; i < cc.Count; i++)
                    {   // rmeove all those curves, which have been used in the created paths
                        if (!useForPathCreation.Contains(cc[i])) vw.Model.Remove(cc[i] as IGeoObject);
                    }
                    vw.Model.Add(created.ToArray());
                    ComposeModellingEntries(new GeoObjectList(created as IEnumerable<IGeoObject>), vw, null);
                }
                return true;
            };
            return mp;
        }

        private IPropertyEntry GetSolidProperties(IView vw, Solid sld, List<Face> fromFaces)
        {
            SelectEntry solidMenus = new SelectEntry("MenuId.Solid", true); // the container for all menus or properties of the solid
            solidMenus.Targets = SelectionTargets.For(new IGeoObject[] { sld });
            solidMenus.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.Add(sld);
                }
                vw.Invalidate(PaintBuffer.DrawingAspect.Select, vw.DisplayRectangle);
                return true;
            };
            if (sld.Owner is Model)
            {   // switch to selection tab and use "old" modification functions like move and delete
                solidMenus.Add(ModifyMenu(new IGeoObject[] { sld }));
                // the delete key is processed by ProcessEditKey with the Targets of this entry
                IPropertyEntry solidProperties = sld.GetShowProperties(cadFrame);
                solidProperties.Label = StringTable.GetString("Object.Properties", StringTable.Category.label);
                solidMenus.Add(solidProperties);
            }

            if (fromFaces != null)
            {
                foreach (Face fc in fromFaces)
                {   // build the menu with extrusions and rotations
                    solidMenus.Add(GetExtensionProperties(fc, lastPickArea, vw).ToArray());
                }
            }
            DirectMenuEntry positionSolid = new DirectMenuEntry("MenuId.Solid.Position");
            positionSolid.ExecuteMenu = (frame) =>
            {
                cadFrame.SetAction(new CenterAction(sld.Shells[0]));
                this.Clear();
                return true;
            };
            positionSolid.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected) feedback.ShadowFaces.Add(sld);
                feedback.Refresh();
                return true;
            };
            solidMenus.Add(positionSolid);
            // Split by plane is always possible
            DirectMenuEntry splitByPlane = new DirectMenuEntry("MenuId.Solid.SplitByPlane");
            splitByPlane.ExecuteMenu = (frame) =>
            {
                cadFrame.SetAction(new SplitSolidByPlane(sld));
                this.Clear();
                return true;
            };
            splitByPlane.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected) feedback.ShadowFaces.Add(sld);
                feedback.Refresh();
                return true;
            };
            solidMenus.Add(splitByPlane);
            // Make intersection lines or path
            DirectMenuEntry planeIntersectionPath = new DirectMenuEntry("MenuId.Solid.PlaneIntersetionPath");
            planeIntersectionPath.ExecuteMenu = (frame) =>
            {
                cadFrame.SetAction(new SolidPlaneIntersectionPathAction(sld));
                this.Clear();
                return true;
            };
            planeIntersectionPath.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected) feedback.ShadowFaces.Add(sld);
                feedback.Refresh();
                return true;
            };
            solidMenus.Add(planeIntersectionPath);


            Model owner = sld.Owner as Model;
            if (owner != null)
            {
                GeoObjectList fromBox = owner.GetObjectsFromBox(sld.GetExtent(0.0));
                List<Solid> otherSolids = new List<Solid>();
                for (int i = 0; i < fromBox.Count; i++)
                {
                    if (fromBox[i] is Solid solid && sld != solid && solid.GetExtent(0.0).Interferes(sld.GetExtent(0.0))) otherSolids.Add(solid);
                }
                if (otherSolids.Count > 0)
                {   // there are other solids close to this solid, it is not guaranteed that these other solids interfere with this solid 
                    Func<bool, IFrame, bool> ShowThisAndAll = (selected, frame) =>
                    {   // this is the standard selection behaviour for BRep operations
                        feedback.Clear();
                        if (selected)
                        {
                            feedback.ShadowFaces.Add(sld);
                            feedback.BackFaces.AddRange(otherSolids);
                        }
                        feedback.Refresh();
                        return true;
                    };
                    Func<bool, IFrame, bool> ShowThis = (selected, frame) =>
                    {   // this is the standard selection behaviour for BRep operations
                        feedback.Clear();
                        if (selected)
                        {
                            feedback.ShadowFaces.Add(sld);
                        }
                        feedback.Refresh();
                        return true;
                    };
                    DirectMenuEntry mhSubtractFrom = new DirectMenuEntry("MenuId.Solid.RemoveFrom");
                    mhSubtractFrom.ExecuteMenu = (frame) =>
                    {
                        this.Clear();
                        frame.SetAction(new SelectSecondSolidAction(sld, BooleanOperation.Operation.difference, subtracted => RememberOperands(subtracted)));
                        return true;
                    };
                    mhSubtractFrom.IsSelected = ShowThis;
                    solidMenus.Add(mhSubtractFrom);
                    DirectMenuEntry mhSubtractFromAll = new DirectMenuEntry("MenuId.Solid.RemoveFromAll");
                    mhSubtractFromAll.ExecuteMenu = (frame) =>
                    {
                        this.Clear();
                        NewBooleanOperation.OperateWithMany(sld, otherSolids, cadFrame, "MenuId.Solid.RemoveFromAll");
                        RememberOperands(sld);
                        return true;
                    };
                    mhSubtractFromAll.IsSelected = ShowThisAndAll;
                    solidMenus.Add(mhSubtractFromAll);
                    DirectMenuEntry mhSubtractAllFromThis = new DirectMenuEntry("MenuId.Solid.RemoveAll");
                    mhSubtractAllFromThis.ExecuteMenu = (frame) =>
                    {
                        this.Clear();
                        NewBooleanOperation.OperateWithMany(sld, otherSolids, cadFrame, "MenuId.Solid.RemoveAll");
                        RememberOperands(otherSolids.ToArray());
                        return true;
                    };
                    mhSubtractAllFromThis.IsSelected = ShowThisAndAll;
                    solidMenus.Add(mhSubtractAllFromThis);
                    DirectMenuEntry mhUniteWith = new DirectMenuEntry("MenuId.Solid.UniteWith");
                    mhUniteWith.ExecuteMenu = (frame) =>
                    {
                        this.Clear();
                        frame.SetAction(new SelectSecondSolidAction(sld, BooleanOperation.Operation.union));
                        return true;
                    };
                    mhUniteWith.IsSelected = ShowThis;
                    solidMenus.Add(mhUniteWith);
                    DirectMenuEntry mhUniteWithAll = new DirectMenuEntry("MenuId.Solid.UniteWithAll");
                    mhUniteWithAll.ExecuteMenu = (frame) =>
                    {
                        this.Clear();
                        NewBooleanOperation.OperateWithMany(sld, otherSolids, cadFrame, "MenuId.Solid.UniteWithAll");
                        return true;
                    };
                    mhUniteWithAll.IsSelected = ShowThisAndAll;
                    solidMenus.Add(mhUniteWithAll);
                    DirectMenuEntry mhIntersectWith = new DirectMenuEntry("MenuId.Solid.IntersectWith");
                    mhIntersectWith.ExecuteMenu = (frame) =>
                    {
                        this.Clear();
                        frame.SetAction(new SelectSecondSolidAction(sld, BooleanOperation.Operation.intersection));
                        return true;
                    };
                    mhIntersectWith.IsSelected = ShowThis;
                    solidMenus.Add(mhIntersectWith);
                    DirectMenuEntry mhIntersectWithAll = new DirectMenuEntry("MenuId.Solid.IntersectWithAll");
                    mhIntersectWithAll.ExecuteMenu = (frame) =>
                    {
                        this.Clear();
                        NewBooleanOperation.OperateWithMany(sld, otherSolids, cadFrame, "MenuId.Solid.IntersectWithAll");
                        return true;
                    };
                    mhIntersectWithAll.IsSelected = ShowThisAndAll;
                    solidMenus.Add(mhIntersectWithAll);
                    DirectMenuEntry mhSplitWith = new DirectMenuEntry("MenuId.Solid.SplitWith");
                    mhSplitWith.ExecuteMenu = (frame) =>
                    {
                        this.Clear();
                        frame.SetAction(new SelectSecondSolidAction(sld, BooleanOperation.Operation.clip));
                        return true;
                    };
                    mhSplitWith.IsSelected = ShowThis;
                    solidMenus.Add(mhSplitWith);
                    DirectMenuEntry mhSplitWithAll = new DirectMenuEntry("MenuId.Solid.SplitWithAll");
                    mhSplitWithAll.ExecuteMenu = (frame) =>
                    {
                        this.Clear();
                        NewBooleanOperation.OperateWithMany(sld, otherSolids, cadFrame, "MenuId.Solid.SplitWithAll");
                        return true;
                    };
                    mhSplitWithAll.IsSelected = ShowThisAndAll;
                    solidMenus.Add(mhSplitWithAll);
                }
            }
            DirectMenuEntry offsetSolid = new DirectMenuEntry("MenuId.offsetSolid"); // replace this solid by the offset (expand or shrink)
            offsetSolid.IsSelected = (selected, frame) =>
            {   // this is the standard selection behaviour for BRep operations
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.Add(sld);
                }
                feedback.Refresh();
                return true;
            };
            offsetSolid.ExecuteMenu = (frame) =>
            {
                cadFrame.SetAction(new OffsetSolidAction(sld));
                this.Clear();
                return true;
            };
            solidMenus.Add(offsetSolid);

            DirectMenuEntry exportSTL = new DirectMenuEntry("MenuId.Export.Solid"); // export this solid to a stl file
            exportSTL.ExecuteMenu = (frame) =>
            {   // show open file dialog
                string filter = StringTable.GetString("File.STEP.Filter") + "|" + StringTable.GetString("File.STL.Filter");

                int filterIndex = 1;
                string filename = frame.Project.FileName;
                while (!string.IsNullOrEmpty(System.IO.Path.GetExtension(filename))) filename = System.IO.Path.GetFileNameWithoutExtension(filename);

                if (cadFrame.UIService.ShowSaveFileDlg("MenuId.Export", StringTable.GetString("MenuId.Export"), filter, ref filterIndex, ref filename) == DialogResult.OK
                    && filename != null)
                {
                    switch (filterIndex)
                    {
                        case 1:
                            {
                                Project stepProject = Project.CreateSimpleProject();
                                Model model = stepProject.GetActiveModel();
                                model.Add(sld.Clone()); // add a clone, otherwise sld will be removed from the current model
                                ExportStep exportStep = new ExportStep();
                                exportStep.WriteToFile(filename, stepProject);
                            }
                            break;
                        case 2:
                            using (PaintToSTL pstl = new PaintToSTL(filename, Settings.GlobalSettings.GetDoubleValue("Export.STL.Precision", 0.005)))
                            {
                                pstl.Init();
                                sld.PaintTo3D(pstl);
                            }
                            break;
                    }
                }
                return true;
            };
            exportSTL.IsSelected = (selected, frame) =>
            {   // this is the standard selection behaviour for BRep operations
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.Add(sld);
                }
                feedback.Refresh();
                return true;
            };
            solidMenus.Add(exportSTL);
            if (sld.Layer != null && sld.Layer.Name == "CADability.Transparent")
            {
                DirectMenuEntry mhtr = new DirectMenuEntry("MenuId.MakeOpaque");
                mhtr.ExecuteMenu = (frame) =>
                {   // reset the layer of this solid
                    Layer layer = sld.UserData.GetData("CADability.OriginalLayer") as Layer;
                    if (layer != null)
                    {
                        sld.Layer = layer;
                        sld.UserData.RemoveUserData("CADability.OriginalLayer");
                    }
                    else
                    {
                        Style sldstl = frame.Project.StyleList.GetDefault(Style.EDefaultFor.Solids);
                        if (sldstl != null && sldstl.Layer != null) sld.Layer = sldstl.Layer;
                    }
                    return true;
                };
                solidMenus.Add(mhtr);
            }
            else
            {
                DirectMenuEntry mhtr = new DirectMenuEntry("MenuId.MakeTransparent");
                mhtr.ExecuteMenu = (frame) =>
                {   // reset the layer of this solid
                    sld.UserData.Add("CADability.OriginalLayer", sld.Layer);
                    Layer layer = frame.Project.LayerList.CreateOrFind("CADability.Transparent");
                    layer.Transparency = 128; // should be configurable
                    sld.Layer = layer;
                    return true;
                };
                solidMenus.Add(mhtr);
            }
            DirectMenuEntry mhhide = new DirectMenuEntry("MenuId.Solid.Hide"); // hide this solid
            mhhide.ExecuteMenu = (frame) =>
            {
                if (!sld.UserData.ContainsData("CADability.OriginalLayer"))
                {
                    if (sld.Layer == null)
                    {
                        Style sldstl = frame.Project.StyleList.GetDefault(Style.EDefaultFor.Solids);
                        if (sldstl != null && sldstl.Layer != null) sld.Layer = sldstl.Layer;
                    }
                    sld.UserData.Add("CADability.OriginalLayer", sld.Layer);
                }
                Layer layer = frame.Project.LayerList.CreateOrFind("CADability.Hidden");
                sld.Layer = layer;
                if (frame.ActiveView is ModelView mv) mv.SetLayerVisibility(layer, false);
                ComposeModellingEntries(new GeoObjectList(), vw, null);
                return true;
            };
            solidMenus.Add(mhhide);

            DirectMenuEntry mhdbg = new DirectMenuEntry("MenuId.Solid.Debug"); // hide this solid
            mhdbg.ExecuteMenu = (frame) =>
            {
                List<Face> faces = new List<Face>();
                Shell shl = sld.Shells[0];
#if DEBUG
                if (!shl.CheckConsistency())
                {

                }
#endif
                return true;
                BoundingBox bc = shl.GetExtent(0.0);
                foreach (Face fc in shl.Faces)
                {
                    Face nurbsFace = Face.Construct();
                    NurbsSurface ns = fc.Surface.ToNurbs(2.0);
                    List<Edge[]> allEdges = [];
                    List<Edge> outlineEdges = [];
                    foreach (Edge edg in fc.OutlineEdges)
                    {
                        ICurve c3d = edg.Curve3D.Clone();
                        if (!edg.Forward(fc)) c3d.Reverse();
                        Edge edge = new Edge(nurbsFace, c3d, nurbsFace, ns.GetProjectedCurve(c3d, Precision.eps), true);
                        outlineEdges.Add(edge);
                    }
                    allEdges.Add(outlineEdges.ToArray());
                    for (int i = 0; i < fc.HoleCount; i++)
                    {
                        List<Edge> holeEdges = [];
                        for (int j = 0; j < fc.HoleEdges(i).Length; ++j)
                        {
                            Edge edg = fc.HoleEdges(i)[j];
                            ICurve c3d = edg.Curve3D.Clone();
                            if (!edg.Forward(fc)) c3d.Reverse();
                            Edge edge = new Edge(nurbsFace, c3d, nurbsFace, ns.GetProjectedCurve(c3d, Precision.eps), true);
                            holeEdges.Add(edge);
                        }
                        allEdges.Add(holeEdges.ToArray());
                    }
                    nurbsFace.Set(ns, allEdges.ToArray());
                    faces.Add(nurbsFace);
                }
                foreach (Face fc in faces)
                {
                    Twist(fc, new GeoPoint(bc.Xmin, bc.Ymin + bc.YDiff / 2, bc.Zmin + bc.ZDiff / 2), new GeoPoint(bc.Xmax, bc.Ymin + bc.YDiff / 2, bc.Zmin + bc.ZDiff / 2), Math.PI / 2);
                }
                Shell[] shls = Make3D.SewFaces(faces.ToArray());
                return true;
            };
            solidMenus.Add(mhdbg);
            return solidMenus;
        }
        private void Twist(Face fc, GeoPoint startPoint, GeoPoint endPoint, double angle)
        {
            if (fc == null) return;
            if (fc.Surface is NurbsSurface ns)
            {
                ns = ns.Clone() as NurbsSurface;
                Plane pln = new Plane(startPoint, endPoint - startPoint);
                for (int i = 0; i < ns.Poles.GetLength(0); i++)
                {
                    for (int j = 0; j < ns.Poles.GetLength(1); j++)
                    {
                        double d = pln.Distance(ns.Poles[i, j]);
                        double r = d / (endPoint - startPoint).Length;
                        ModOp rot = ModOp.Rotate(startPoint, endPoint - startPoint, angle * r);
                        ns.Poles[i, j] = rot * ns.Poles[i, j];
                    }
                }
            }
        }
        /// <summary>
        /// A menu entry, which adds all edges that are tangentially connected to the provided <paramref name="edges"/>
        /// to the current selection. Returns null, if there are no such edges.
        /// </summary>
        private DirectMenuEntry? GetExtendTangentiallyEntry(IEnumerable<Edge> edges)
        {
            HashSet<Edge> startEdges = new HashSet<Edge>(edges);
            HashSet<Edge> tangentialEdges = Shell.TangentiallyConnectedEdges(startEdges);
            tangentialEdges.UnionWith(Shell.ConnectedSameGeometryEdges(tangentialEdges)); // like a click on an edge selects the same geometry edges
            if (tangentialEdges.IsSubsetOf(startEdges)) return null; // nothing to extend
            GeoObjectList feedbackCurves = Helper.ThickCurvesFromEdges(tangentialEdges);
            DirectMenuEntry extendTangentially = new DirectMenuEntry("MenuId.Edge.ExtendTangentially");
            extendTangentially.ExecuteMenu = (frame) =>
            {   // keep the current selection (there may also be faces or curves selected) and add the tangential edges
                GeoObjectList newSelection = new GeoObjectList(currentlySelected);
                foreach (Edge edge in tangentialEdges)
                {
                    if (edge.Curve3D is IGeoObject go && !currentlySelected.Contains(go)) newSelection.Add(go);
                }
                ComposeModellingEntries(newSelection, frame.ActiveView, null);
                return true;
            };
            extendTangentially.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected) feedback.ShadowFaces.AddRange(feedbackCurves);
                feedback.Refresh();
                return true;
            };
            return extendTangentially;
        }

        private IPropertyEntry GetEdgeProperties(IView vw, Edge edg, Axis clickBeam)
        {
            if (edg.PrimaryFace == null || edg.SecondaryFace == null || !(edg.PrimaryFace.Owner is Shell)) return null;
            Shell? owningShell = edg.PrimaryFace.Owner as Shell;


            SelectEntry edgeMenus = new SelectEntry("MenuId.Edge", true); // the container for all edge related menus or properties
            HashSet<Edge> edges = Shell.ConnectedSameGeometryEdges(new Edge[] { edg });
            edgeMenus.Targets = SelectionTargets.For(edges.Select(e => e.Curve3D as IGeoObject)); // edges can only be copied, never modified
            GeoObjectList selection = Helper.ThickCurvesFromEdges(edges);
            edgeMenus.IsSelected = (selected, frame) =>
            {   // show the provided edge and the "same geometry connected" edges as feedback
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.AddRange(selection);
                }
                feedback.Refresh();
                return true;
            };

            DirectMenuEntry? extendTangentially = GetExtendTangentiallyEntry(edges);
            if (extendTangentially != null) edgeMenus.Add(extendTangentially);

            if (edg.Curve3D is Ellipse && (edg.PrimaryFace.Surface is CylindricalSurface || edg.SecondaryFace.Surface is CylindricalSurface
                || edg.PrimaryFace.Surface is ConicalSurface || edg.SecondaryFace.Surface is ConicalSurface))
            {   // lets try to change the radius of this edge
                HashSet<Face> affectedFaces = new HashSet<Face>();
                foreach (Edge edge in edges)
                {
                    affectedFaces.Add(edge.PrimaryFace);
                    affectedFaces.Add(edge.SecondaryFace);
                }
                for (int i = 0; i < 2; ++i)
                {
                    string resourceId = string.Empty;
                    switch (i)
                    {
                        case 0: resourceId = "MenuId.Edge.Radius"; break;
                        case 1: resourceId = "MenuId.Edge.Diameter"; break;
                    }
                    DirectMenuEntry edgeRadiusOrDiameter = new DirectMenuEntry(resourceId);
                    edgeRadiusOrDiameter.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected)
                        {
                            feedback.ShadowFaces.AddRange(selection);
                            feedback.FrontFaces.AddRange(affectedFaces);
                        }
                        feedback.Refresh();
                        return true;
                    };
                    bool useDiameter = i == 1;
                    edgeRadiusOrDiameter.ExecuteMenu = (frame) =>
                    {
                        cadFrame.SetAction(new ParametricsEdgeRadiusAction(edges, GeoPoint.Invalid, useDiameter));
                        return true;
                    };
                    edgeMenus.Add(edgeRadiusOrDiameter);
                }
            }
            DirectMenuEntry mhdist = new DirectMenuEntry("MenuId.Parametrics.DistanceTo");
            // mhdist.Target = new ParametricsDistanceActionOld(edg, cadFrame); 
            // TODO!
            edgeMenus.Add(mhdist);

            if (!edg.IsTangentialEdge() && edg.SecondaryFace != null)
            {
                DirectMenuEntry makeFillet = new DirectMenuEntry("MenuId.Fillet");
                makeFillet.ExecuteMenu = (frame) =>
                {
                    cadFrame.SetAction(new RoundEdgesAction(edges));
                    return true;
                };
                makeFillet.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected) feedback.ShadowFaces.AddRange(selection);
                    feedback.Refresh();
                    return true;
                };
                edgeMenus.Add(makeFillet);

                DirectMenuEntry makeChamfer = new DirectMenuEntry("MenuId.Chamfer");
                makeChamfer.ExecuteMenu = (frame) =>
                {
                    cadFrame.SetAction(new ChamferEdgesAction(edges));
                    return true;
                };
                makeChamfer.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected) feedback.ShadowFaces.AddRange(selection);
                    feedback.Refresh();
                    return true;
                };
                edgeMenus.Add(makeChamfer);

                (Axis rotationAxis1, GeoVector fromHere1, GeoVector toHere1) = ParametricsAngleAction.GetRotationAxis(edg.PrimaryFace, edg.SecondaryFace, clickBeam);
                if (rotationAxis1.IsValid)
                {
                    DirectMenuEntry rotateMenu = new DirectMenuEntry("MenuId.FaceAngle");
                    rotateMenu.ExecuteMenu = (frame) =>
                    {
                        ParametricsAngleAction pa = new ParametricsAngleAction(edg.PrimaryFace, edg.SecondaryFace, rotationAxis1, fromHere1, toHere1, edg, cadFrame);
                        cadFrame.SetAction(pa);
                        return true;
                    };
                    rotateMenu.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        GeoObjectList feedbackArrow = FeedbackArrow.MakeArcArrow(owningShell, rotationAxis1, fromHere1, toHere1, vw, FeedbackArrow.ArrowFlags.secondRed);
                        if (selected) feedback.Arrows.AddRange(feedbackArrow);
                        feedback.Refresh();
                        return true;
                    };
                    edgeMenus.Add(rotateMenu);
                }
                (Axis rotationAxis2, GeoVector fromHere2, GeoVector toHere2) = ParametricsAngleAction.GetRotationAxis(edg.SecondaryFace, edg.PrimaryFace, clickBeam);
                if (rotationAxis1.IsValid)
                {
                    DirectMenuEntry rotateMenu = new DirectMenuEntry("MenuId.FaceAngle");
                    rotateMenu.ExecuteMenu = (frame) =>
                    {
                        ParametricsAngleAction pa = new ParametricsAngleAction(edg.SecondaryFace, edg.PrimaryFace, rotationAxis2, fromHere2, toHere2, edg, cadFrame);
                        cadFrame.SetAction(pa);
                        return true;
                    };
                    rotateMenu.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        GeoObjectList feedbackArrow = FeedbackArrow.MakeArcArrow(owningShell, rotationAxis2, fromHere2, toHere2, vw, FeedbackArrow.ArrowFlags.secondRed);
                        if (selected) feedback.Arrows.AddRange(feedbackArrow);
                        feedback.Refresh();
                        return true;
                    };
                    edgeMenus.Add(rotateMenu);
                }
            }
            return edgeMenus;
        }

        private IPropertyEntry GetFaceProperties(IView vw, Face fc, Axis clickBeam)
        {
            // if (!(fc.Owner is Shell)) return null; also handle faces which are not part of a shell
            HashSet<Face> faces = Shell.ConnectedSameGeometryFaces(new Face[] { fc }); // in case of half cylinders etc. use the whole cylinder

            // where did the user touch the face? We need this point for the display of the dimensioning arrow
            if (!clickBeam.Location.IsValid || clickBeam.Direction.IsNullVector()) return null; // face inserted by clipboard insert

            // check whether the clickBeam intersects the face
            GeoPoint2D[] ips2d = fc.Surface.GetLineIntersection(clickBeam.Location, clickBeam.Direction);
            if (ips2d.Length > 1)
            {
                double minPos = double.MaxValue;
                for (int i = 0; i < ips2d.Length; i++)
                {
                    bool isInside = false;
                    foreach (Face face in faces)
                    {
                        if (face.Contains(ref ips2d[i], true)) isInside = true;
                    }
                    if (isInside)
                    {
                        GeoPoint p = fc.Surface.PointAt(ips2d[i]);
                        double pos = Geometry.LinePar(clickBeam.Location, clickBeam.Direction, p);
                        if (pos < minPos)
                        {
                            minPos = pos;
                            ips2d[0] = ips2d[i];
                        }
                    }
                }
            }

            GeoPoint touchingPoint; // the point where to attach the dimension feedback
            if (ips2d.Length == 0) touchingPoint = fc.Surface.PointAt(fc.Area.GetSomeInnerPoint());
            else touchingPoint = fc.Surface.PointAt(ips2d[0]);

            // faceEntry: a simple group entry, which contains all face modelling menus
            SelectEntry faceEntries = new SelectEntry("MenuId.Face", true); // only handles selection
            // a free face (or the hatch it belongs to) may be modified, a face of a shell is only copied (also when dragged)
            faceEntries.Targets = SelectionTargets.For(faces.Select(f => f.Owner is Hatch h && h.Owner is Model ? h : (IGeoObject)f).Distinct(), dragCopies: true);
            IPropertyEntry faceProperties = fc.GetShowProperties(cadFrame);
            faceProperties.Label = StringTable.GetString("Object.Properties", StringTable.Category.label);
            faceEntries.Add(faceProperties);
            faceEntries.IsSelected = (selected, frame) =>
            {   // show the provided face and the "same geometry connected" faces as feedback
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.AddRange(faces.ToArray());
                }
                feedback.Refresh();
                return true;
            };

            if (fc.Owner is Model)
            {
                faceEntries.Add(ModifyMenu(new IGeoObject[] { fc }));
            }


            // add more menus for faces with specific surfaces
            faceEntries.Add(GetSurfaceSpecificSubmenus(fc, vw, touchingPoint).ToArray());

            if (fc.Owner is Shell owningShell)
            {
                // check whether we can mate
                Model model = owningShell.Owner as Model;
                if (model == null && owningShell.Owner!=null) model = (owningShell.Owner as Solid).Owner as Model;
                bool canMate = false;
                if (model != null)
                {
                    foreach (IGeoObject geoObject in model)
                    {
                        if (geoObject is Solid && geoObject != owningShell.Owner) canMate = true;
                        if (geoObject is Shell && geoObject != owningShell) canMate = true;
                        if (canMate) break;
                    }
                }
                if (canMate)
                {
                    DirectMenuEntry mate = new DirectMenuEntry("MenuId.Mate");
                    mate.ExecuteMenu = (frame) =>
                    {
                        MateFacesAction po = new MateFacesAction(fc);
                        cadFrame.SetAction(po);
                        return true;
                    };
                    mate.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected)
                        {
                            feedback.FrontFaces.Add(fc);
                        }
                        feedback.Refresh();
                        return true;
                    };
                    faceEntries.Add(mate);
                }

                // hollow out the solid, the clicked face is the first opening
                if (owningShell.Owner is Solid)
                {
                    DirectMenuEntry makeHollow = new DirectMenuEntry("MenuId.MakeHollow");
                    makeHollow.ExecuteMenu = (frame) =>
                    {
                        MakeHollowAction mha = new MakeHollowAction(fc);
                        frame.SetAction(mha);
                        return true;
                    };
                    makeHollow.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected)
                        {
                            feedback.FrontFaces.Add(fc);
                        }
                        feedback.Refresh();
                        return true;
                    };
                    faceEntries.Add(makeHollow);
                }

                // can we find a thickness or gauge in the shell?
                double thickness = owningShell.GetGauge(fc, out HashSet<Face> frontSide, out HashSet<Face> backSide);
                if (thickness != double.MaxValue && thickness > 0.0 && frontSide.Count > 0)
                {
                    DirectMenuEntry gauge = new DirectMenuEntry("MenuId.Gauge");
                    gauge.ExecuteMenu = (frame) =>
                    {
                        ParametricsOffsetAction po = new ParametricsOffsetAction(frontSide, backSide, cadFrame, fc, touchingPoint, thickness);
                        cadFrame.SetAction(po);
                        return true;
                    };
                    gauge.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected)
                        {
                            feedback.FrontFaces.AddRange(frontSide.ToArray());
                            feedback.FrontFaces.AddRange(backSide.ToArray());
                            feedback.Arrows.AddRange(FeedbackArrow.MakeLengthArrow(owningShell, fc, backSide.First(), fc, fc.Surface.GetNormal(fc.Surface.PositionOf(touchingPoint)), touchingPoint, vw, FeedbackArrow.ArrowFlags.secondRed));
                        }
                        feedback.Refresh();
                        return true;
                    };
                    faceEntries.Add(gauge);
                }
                // is there a way to center these faces in the shell?
                // betterprovide a test, whether this is possible at all
                {
                    DirectMenuEntry center = new DirectMenuEntry("MenuId.Center");
                    center.ExecuteMenu = (frame) =>
                    {
                        ParametricsCenterAction pca = new ParametricsCenterAction(faces);
                        frame.SetAction(pca);
                        return true;
                    };
                    center.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected)
                        {
                            feedback.ShadowFaces.AddRange(faces.ToArray());
                        }
                        feedback.Refresh();
                        return true;
                    };
                    faceEntries.Add(center);
                }
                // a menu to allow the distance to another face or edge be selected in the action
                DirectMenuEntry faceDistTo = new DirectMenuEntry("MenuId.FaceDistanceTo");
                faceDistTo.ExecuteMenu = (frame) =>
                {
                    ParametricPositionAction pp = new ParametricPositionAction(faces, fc, touchingPoint);
                    frame.SetAction(pp);
                    return true;
                };
                faceDistTo.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected)
                    {
                        feedback.FrontFaces.Add(fc);
                    }
                    feedback.Refresh();
                    return true;
                };
                faceEntries.Add(faceDistTo);

                // what distances on the face can we find
                int n = owningShell.GetFaceDistances(fc, touchingPoint, out List<Face> distanceTo, out List<double> distance, out List<GeoPoint> pointsFrom, out List<GeoPoint> pointsTo);
                for (int j = 0; j < n; j++)
                {
                    if (backSide == null || !backSide.Contains(distanceTo[j])) // this is not already used as gauge
                    {
                        HashSet<Face> capturedFaceI = new HashSet<Face>(new Face[] { fc });
                        HashSet<Face> capturedDistTo = new HashSet<Face>(new Face[] { distanceTo[j] });
                        double capturedDistance = distance[j];
                        GeoPoint capturedPoint1 = pointsFrom[j];
                        GeoPoint capturedPoint2 = pointsTo[j];
                        DirectMenuEntry faceDist = new DirectMenuEntry("MenuId.FaceDistance");
                        faceDist.ExecuteMenu = (frame) =>
                        {
                            ParametricsDistanceAction pd = new ParametricsDistanceAction(capturedDistTo, capturedFaceI, capturedPoint2, capturedPoint1, touchingPoint, cadFrame);
                            frame.SetAction(pd);
                            return true;
                        };
                        faceDist.IsSelected = (selected, frame) =>
                        {
                            feedback.Clear();
                            if (selected)
                            {
                                feedback.FrontFaces.AddRange(capturedFaceI.ToArray());
                                feedback.BackFaces.AddRange(capturedDistTo.ToArray());
                                feedback.Arrows.AddRange(FeedbackArrow.MakeLengthArrow(owningShell, capturedFaceI.First(), capturedDistTo.First(), fc,
                                    capturedPoint2 - capturedPoint1, touchingPoint, vw, FeedbackArrow.ArrowFlags.secondRed));
                            }
                            feedback.Refresh();
                            return true;
                        };
                        faceEntries.Add(faceDist);
                    }
                }
                // Check for possibilities to rotate this face.
                List<DirectMenuEntry> rotateMenus = new List<DirectMenuEntry>();
                if (fc.Surface is PlaneSurface ps)
                {
                    foreach (Edge edge in fc.OutlineEdges)
                    {
                        if (!edge.IsTangentialEdge())
                        {
                            Face capturedFace = fc;
                            Face otherFace = edge.OtherFace(fc);
                            if (otherFace != null)
                            {
                                (Axis rotationAxis, GeoVector fromHere, GeoVector toHere) = ParametricsAngleAction.GetRotationAxis(fc, otherFace, clickBeam);
                                if (rotationAxis.IsValid)
                                {
                                    DirectMenuEntry rotateMenu = new DirectMenuEntry("MenuId.FaceAngle");
                                    rotateMenu.ExecuteMenu = (frame) =>
                                    {
                                        ParametricsAngleAction pa = new ParametricsAngleAction(capturedFace, otherFace, rotationAxis, fromHere, toHere, edge, cadFrame);
                                        frame.SetAction(pa);
                                        return true;
                                    };
                                    rotateMenu.IsSelected = (selected, frame) =>
                                    {
                                        feedback.Clear();
                                        GeoObjectList feedbackArrow = FeedbackArrow.MakeArcArrow(owningShell, rotationAxis, fromHere, toHere, vw, FeedbackArrow.ArrowFlags.secondRed);
                                        if (selected)
                                        {
                                            feedback.Arrows.AddRange(feedbackArrow);
                                        }
                                        feedback.Refresh();
                                        return true;
                                    };
                                    rotateMenus.Add(rotateMenu);
                                    if (rotateMenus.Count > 10) break; // not meaningful, too many menus
                                }
                            }
                        }
                    }
                }
                if (rotateMenus.Count > 0)
                {
                    if (rotateMenus.Count == 1) faceEntries.Add(rotateMenus[0]);
                    else
                    {
                        SimplePropertyGroup rm = new SimplePropertyGroup("MenuId.FacesAngle");
                        rm.Add(rotateMenus.ToArray());
                        faceEntries.Add(rm);
                    }
                }
                // else: more to come!
            }
            return faceEntries;
        }
        private List<IPropertyEntry> GetExtensionProperties(Face fc, Projection.PickArea pa, IView vw)
        {
            List<IPropertyEntry> res = new List<IPropertyEntry>();
            if (!(fc.Owner is Shell)) return res;
            FindExtrusionLoops(fc, pa, out List<ICurve[]> loopCurves, out List<Face[]> loopFaces, out List<Edge[]> loopEdges, out List<Plane> loopPlanes, out List<SimpleShape> loopShapes, out GeoPoint pointOnFace);
            for (int i = 0; i < loopCurves.Count; i++)
            {
                Face extrFace = Face.MakeFace(new PlaneSurface(loopPlanes[i]), loopShapes[i]);
                // in order to show an arrow on menu selection, we use the maximum extent of the selected face in direction of the plane
                Face toGetExtent = fc.Clone() as Face;
                toGetExtent.Modify(loopPlanes[i].CoordSys.GlobalToLocal);
                BoundingBox ext = toGetExtent.GetBoundingCube();
                GeoPoint zmax = loopPlanes[i].CoordSys.LocalToGlobal * new GeoPoint(0, 0, ext.Zmax);
                GeoPoint zmin = loopPlanes[i].CoordSys.LocalToGlobal * new GeoPoint(0, 0, ext.Zmin);
                Plane arrowPlane = new Plane(loopPlanes[i].Location, fc.Surface.GetNormal(fc.PositionOf(loopPlanes[i].Location)));
                // GeoObjectList feedbackArrow = vw.Projection.MakeArrow(zmin, zmax, arrowPlane, Projection.ArrowMode.circleArrow);
                // which part of the face is used for meassurement? Try to fingd an edge or a vertex with the appropriate distance
                object maxObject = null, minObject = null;
                foreach (Edge edg in fc.Edges)
                {
                    if (Math.Abs(loopPlanes[i].Distance(edg.Vertex1.Position) - ext.Zmax) < Precision.eps && maxObject == null) maxObject = edg.Vertex1;
                    if (Math.Abs(loopPlanes[i].Distance(edg.Vertex1.Position) - ext.Zmin) < Precision.eps && minObject == null) minObject = edg.Vertex1;
                    if (Math.Abs(loopPlanes[i].Distance(edg.Vertex2.Position) - ext.Zmax) < Precision.eps && maxObject == null) maxObject = edg.Vertex2;
                    if (Math.Abs(loopPlanes[i].Distance(edg.Vertex2.Position) - ext.Zmin) < Precision.eps && minObject == null) minObject = edg.Vertex2;
                }
                if (minObject == null)
                {   // nothing found, maybe it is an edge like an arc, where we use the maximum or minimum distance
                    minObject = fc.Edges.MinBy(e => loopPlanes[i].Distance(e.Vertex1.Position)).Vertex1;
                }
                if (maxObject == null)
                {   // nothing found, maybe it is an edge like an arc, where we use the maximum or minimum distance
                    maxObject = fc.Edges.MinBy(e => -loopPlanes[i].Distance(e.Vertex1.Position)).Vertex1;
                }
                DirectMenuEntry extrudeMenu = new DirectMenuEntry("MenuId.ExtrusionLength");
                Face[] lfaces = loopFaces[i]; // captured values
                Edge[] ledges = loopEdges[i];
                Plane lplane = loopPlanes[i];
                extrudeMenu.IsSelected = (selected, frame) =>
                {
                    if (selected)
                    {
                        GeoObjectList feedbackArrow = FeedbackArrow.MakeLengthArrow(fc.Owner as Shell, minObject, maxObject, fc, lplane.Normal, pointOnFace, vw);
                        feedback.Clear();
                        feedback.SelectedObjects.Add(extrFace);
                        feedback.Arrows.AddRange(feedbackArrow);
                        feedback.Refresh();
                    }
                    return true;
                };
                extrudeMenu.ExecuteMenu = (menuId) =>
                {
                    GeoVector crossDir = lplane.Normal ^ fc.Surface.GetNormal(fc.PositionOf(pointOnFace));
                    Face arrow1 = FeedbackArrow.MakeSimpleTriangle(pointOnFace, lplane.Normal, crossDir, vw.Projection);
                    Face arrow2 = FeedbackArrow.MakeSimpleTriangle(pointOnFace, -lplane.Normal, -crossDir, vw.Projection);
                    ParametricsExtrudeAction? ppea = ParametricsExtrudeAction.Create(fc.Owner as Shell, extrFace, pointOnFace, [arrow1, arrow2], minObject, maxObject, cadFrame);
                    ParametricsExtrudeActionOld pea = new ParametricsExtrudeActionOld(minObject, maxObject, lfaces, ledges, lplane, extrFace,
                        pointOnFace, new Face[] { arrow1, arrow2 }, cadFrame);
                    cadFrame.SetAction(pea);
                    return true;
                };
                res.Add(extrudeMenu);
            }
            return res;
        }

        /// <summary>
        /// True, if all faces of the axis line <paramref name="axis"/> (see <see cref="Shell.FeatureAxis"/>) belong to <paramref name="featureFaces"/>.
        /// </summary>
        private static bool AxisBelongsTo(Line axis, IEnumerable<Face> featureFaces)
        {
            if (!(axis.UserData.GetData("CADability.AxisOf") is Face[] axisFaces) || axisFaces.Length == 0) return false;
            HashSet<Face> inFeature = new HashSet<Face>(featureFaces);
            return axisFaces.All(f => inFeature.Contains(f));
        }

        /// <summary>
        /// Add the properties of a feature or detail of a solid to the list of modelling properties
        /// </summary>
        /// <param name="vw"></param>
        /// <param name="featureFaces">Faces of the shell, which belong to the feature</param>
        /// <param name="connection">Additional faces, which seperate the feature from the shell</param>
        /// <param name="isGap">Is a hole in the solid or part standing out</param>
        /// <param name="axisLines">selected axis lines; one which belongs to the feature is used as the reference on the moved part when positioning</param>
        private IPropertyEntry GetFeatureProperties(IView vw, IEnumerable<Face> featureFaces, List<Face> connection, bool isGap, IEnumerable<Line> axisLines = null)
        {
            // return null; // sometimes takes too long and messes up some objects
            if (featureFaces.Count() == 1 && connection.Count == 1)
            {
                if (featureFaces.First().Surface.SameGeometry(featureFaces.First().Domain, connection[0].Surface, connection[0].Domain, Precision.eps, out ModOp2D _))
                    return null;
            }

            Dictionary<Edge, Edge> clonedEdges = new Dictionary<Edge, Edge>();
            Dictionary<Vertex, Vertex> clonedVertices = new Dictionary<Vertex, Vertex>();
            List<Face> ff = new List<Face>(featureFaces.Select(fc => fc.Clone(clonedEdges, clonedVertices) as Face));
            GeoPoint2D uv = ff[0].Area.GetSomeInnerPoint(); // testpoint for orientation
            GeoPoint xyz = ff[0].Surface.PointAt(uv);
            GeoVector normal = ff[0].Surface.GetNormal(uv);
            foreach (Face fc in connection)
            {
                fc.ReverseOrientation();
            }
            ff.AddRange(connection.Select(fc => fc.Clone() as Face));
            BoundingBox ext = BoundingBox.EmptyBoundingBox;
            ext.MinMax(ff);
            Shell.ConnectFaces(ff.ToArray(), Math.Max(Precision.eps, ext.Size * 1e-6));
            Shell feature = Shell.FromFaces(ff.ToArray());
            feature.AssertOutwardOrientation();
            uv = ff[0].Surface.PositionOf(xyz);
            bool wasInverse = normal * ff[0].Surface.GetNormal(uv) < 0;
#if DEBUG
            //bool ok = feature.CheckConsistency();
#endif
            //double v = feature.Volume(ext.Size / 1000); // maybe it is totally flat
            //if (v < Precision.eps) return null; // Volume calculation is too slow
            Solid featureSolid = Solid.MakeSolid(feature.Clone() as Shell);
            Shell shell = featureFaces.First().Owner as Shell; // this is the original shell of the solid
            SelectEntry featureMenu = new SelectEntry("MenuId.Feature", true);
            // a feature is never modified as a whole, but it can be copied or dragged as a solid
            featureMenu.Targets = new SelectionTargets(new IGeoObject[0], new IGeoObject[] { Solid.MakeSolid(feature.Clone() as Shell) }, dragCopies: true);
            featureMenu.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected)
                {
                    feedback.FrontFaces.Add(feature);
                }
                feedback.Refresh();
                return true;
            };

            DirectMenuEntry copyFeature = new DirectMenuEntry("MenuId.Feature.CopyToClipboard");
            DirectMenuEntry positionFeature = new DirectMenuEntry("MenuId.Feature.Position");
            DirectMenuEntry nameFeature = new DirectMenuEntry("MenuId.Feature.Name");
            DirectMenuEntry removeFeature = new DirectMenuEntry("MenuId.Feature.Remove");
            DirectMenuEntry splitFeature = new DirectMenuEntry("MenuId.Feature.Split");
            featureMenu.Add(new IPropertyEntry[] { copyFeature, positionFeature, nameFeature, removeFeature, splitFeature });
            // a selected axis of the feature is the preset reference on the moved part
            Line movingAxis = axisLines?.FirstOrDefault(l => AxisBelongsTo(l, featureFaces));
            copyFeature.ExecuteMenu = (menuId) =>
            {
                Solid sldToCopy = Solid.MakeSolid(feature.Clone() as Shell);
                cadFrame.UIService.SetClipboardData(new GeoObjectList(sldToCopy), true);
                Clear();
                return true;
            };
            copyFeature.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                feedback.FrontFaces.Add(feature);
                feedback.Refresh();
                return true;
            };
            positionFeature.ExecuteMenu = (frame) =>
            {
                PositionAction pa = new PositionAction(new FeaturePart(shell, featureFaces, feature, isGap), movingAxis);
                frame.SetAction(pa);
                Clear();
                return true;
            };
            positionFeature.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                feedback.FrontFaces.Add(feature);
                feedback.Refresh();
                return true;
            };
            nameFeature.ExecuteMenu = (frame) =>
            {
                string name = shell.GetNewFeatureName();
                shell.AddFeature(name, featureFaces);
                if (shell.Owner is Solid sld)
                {
                    // show the solid with its properties, which contain the new feature name to be edited
                    ComposeModellingEntries(new GeoObjectList(sld), cadFrame.ActiveView, null);
                    IPropertyEntry toEdit = cadFrame.ControlCenter.FindItem(name);
                    if (toEdit != null)
                    {

                        List<IPropertyEntry> parents = new List<IPropertyEntry>();
                        if (toEdit != null)
                        {
                            IPropertyEntry p = toEdit;
                            while ((p = p.Parent as IPropertyEntry) != null)
                            {
                                parents.Add(p);
                            }
                            IPropertyPage propertyPage = parents[parents.Count - 1].Parent as IPropertyPage;
                            if (propertyPage != null)
                            {
                                for (int k = parents.Count - 1; k >= 0; --k)
                                {
                                    propertyPage.OpenSubEntries(parents[k], true);
                                }
                                toEdit.StartEdit(false);
                            }
                        }
                    }
                }
                return true;
            };
            nameFeature.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                feedback.FrontFaces.Add(feature);
                feedback.Refresh();
                return true;
            };
            removeFeature.ExecuteMenu = (frame) =>
            {
                bool addRemoveOk = shell.AddAndRemoveFaces(connection, featureFaces);
                feedback.Clear();
                feedback.Refresh();
                Clear();
                return true;
            };
            splitFeature.ExecuteMenu = (frame) =>
            {
                feedback.Clear();
                feedback.Refresh();
                Solid solid = shell.Owner as Solid;
                Solid[] remaining = Solid.Subtract(solid, featureSolid);
                if (remaining != null && remaining.Length > 0)
                {
                    IGeoObjectOwner owner = solid.Owner;
                    owner.Remove(solid);
                    for (int i = 0; i < remaining.Length; ++i) owner.Add(remaining[i]);
                    owner.Add(featureSolid);
                    ComposeModellingEntries(new GeoObjectList(featureSolid), vw, null);
                }
                else
                {
                    Clear();
                }
                return true;
            };
            return featureMenu;
        }
        /// <summary>
        /// There is a face <paramref name="fc"/> pointed at by <paramref name="pa"/>. We try to find a loop of curves on faces
        /// passing through pa. This loop msut be perpendicular to all edges it crosses, so that it could have been used 
        /// in an extrusion operation to build all faces, which are touched by the loop curves. To each loop curve there is a face,
        /// on which this curve resides. There may be several (or none) loops and sets of faces as a result. For each result there 
        /// is also a plane, in which all loop curves reside and which is the plane at which the shell can be split to extent or shrink 
        /// the shape along the edges.
        /// </summary>
        /// <param name="fc"></param>
        /// <param name="pa"></param>
        /// <param name="loopCurves"></param>
        /// <param name="loopFaces"></param>
        /// <param name="loopEdges"></param>
        /// <param name="loopPlanes"></param>
        /// <returns></returns>
        private void FindExtrusionLoops(Face fc, Projection.PickArea pa, out List<ICurve[]> loopCurves, out List<Face[]> loopFaces,
            out List<Edge[]> loopEdges, out List<Plane> loopPlanes, out List<SimpleShape> loopShapes, out GeoPoint pointOnFace)
        {
            loopCurves = new List<ICurve[]>();
            loopFaces = new List<Face[]>();
            loopEdges = new List<Edge[]>();
            loopPlanes = new List<Plane>();
            loopShapes = new List<SimpleShape>();
            pointOnFace = GeoPoint.Invalid;
            List<Plane> planeCandidates = new List<Plane>();
            List<Edge> edgeCandidates = new List<Edge>();
            // find the point, which was hit by the mouse
            GeoPoint[] ips = fc.GetLineIntersection(pa.FrontCenter, pa.Direction);
            if (ips.Length > 0)
            {
                pointOnFace = ips.MinBy(p => (p | pa.FrontCenter)); // this is the point on the face, defined by the mouse position (and closest to the viewer)
                Shell shell = fc.Owner as Shell;
                // now find edges on the outline of the face, which are candidates for extrusion, i.e. are lines and the direction is a extrusion direction of the face
                List<GeoVector> directions = new List<GeoVector>();
                foreach (Edge edge in fc.OutlineEdges)
                {
                    if (edge.Curve3D is Line line && fc.Surface.IsExtruded(line.StartDirection))
                    {
                        if (!directions.Exists(d => Precision.SameDirection(d, line.StartDirection, false)))
                        {
                            directions.Add(line.StartDirection);
                        }
                    }
                }
                // we create an octtree of the edges of the shell to have fast acces to the edges from a point
                BoundingBox ext = shell.GetExtent(0.0); // for symmetric objects this sometimes leads to problems, because we later try to find edges from a point
                OctTree<EdgeInOctTree> edgeOctTree = new OctTree<EdgeInOctTree>(ext, Precision.eps);
                edgeOctTree.AddMany(shell.Edges.Select(e => new EdgeInOctTree(e)));

                for (int i = 0; i < Math.Min(directions.Count, 10); i++) // all possible extrusion directions found for the face fc
                {
                    Plane plane = new Plane(pointOnFace, directions[i]); // the plane perpendicular to the possible extrusion direction
                    PlaneSurface planeSurface = new PlaneSurface(plane); // the same plane as a surface
                    ICurve[] intCrvs = shell.GetPlaneIntersection(planeSurface); // it would be better, if GetPlaneIntersection could return the faces and edges, which are intersected
                    ICurve2D[] intCrvs2D = new ICurve2D[intCrvs.Length];
                    for (int j = 0; j < intCrvs.Length; j++)
                    {
                        intCrvs2D[j] = planeSurface.GetProjectedCurve(intCrvs[j], 0.0);
                    }
                    CompoundShape cs = CompoundShape.CreateFromList(intCrvs2D, Precision.eps);
                    if (cs == null) continue;
                    for (int j = 0; j < cs.SimpleShapes.Length; ++j)
                    {
                        Border.Position pos = cs.SimpleShapes[j].GetPosition(GeoPoint2D.Origin, Precision.eps);
                        bool validShape = true;
                        if (pos == Border.Position.OnCurve)
                        {   // There must be a SimpleShape which passes through (0,0), since the plane's location is on the face
                            // The point (0,0) might also reside on a hole, which is no problem.
                            List<ICurve> crvs = new List<ICurve>();
                            List<Edge> edges = new List<Edge>();
                            foreach (ICurve2D curve2D in cs.SimpleShapes[j].Segments)
                            {
                                crvs.Add(planeSurface.Make3dCurve(curve2D));
                                GeoPoint pointOnEdge = planeSurface.PointAt(curve2D.EndPoint);
                                EdgeInOctTree[] eo = edgeOctTree.GetObjectsFromBox(new BoundingBox(pointOnEdge, ext.Size / 1000)); // search from point failed sometimes
                                Edge edgeFound = null;
                                foreach (Edge edg in eo.Select(e => e.Edge))
                                {
                                    if (edg.Curve3D is Line line)
                                    {
                                        if ((line as ICurve).DistanceTo(planeSurface.PointAt(curve2D.EndPoint)) < Precision.eps &&
                                            Precision.SameDirection(line.StartDirection, directions[i], false))
                                        {
                                            edgeFound = edg;
                                            break;
                                        }
                                    }
                                }
                                if (edgeFound != null) { edges.Add(edgeFound); }
                                else
                                {
                                    validShape = false;
                                    break;
                                }
                            }
                            if (validShape)
                            {   // all vertices of the simpleshape have a corresponding edge
                                HashSet<Face> hFaces = new HashSet<Face>();
                                foreach (Edge edg in edges)
                                {
                                    hFaces.Add(edg.PrimaryFace);
                                    hFaces.Add(edg.SecondaryFace);
                                }
                                loopCurves.Add(crvs.ToArray());
                                loopFaces.Add(hFaces.ToArray());
                                loopEdges.Add(edges.ToArray());
                                loopPlanes.Add(plane);
                                loopShapes.Add(cs.SimpleShapes[j]);
                            }
                        }
                        else
                        {
                            validShape = false;
                        }
                    }
                }
            }
        }
        private bool CanMakePath(List<ICurve> curves)
        {
            List<GeoPoint> points = new List<GeoPoint>();
            for (int i = 0; i < curves.Count; i++)
            {
                if (!curves[i].IsClosed)
                {
                    for (int j = 0; j < points.Count; j++)
                    {
                        if (Precision.IsEqual(curves[i].StartPoint, points[j])) return true;
                        if (Precision.IsEqual(curves[i].EndPoint, points[j])) return true;
                    }
                    points.Add(curves[i].StartPoint);
                    points.Add(curves[i].EndPoint);
                }
            }
            return false;
        }
        internal void OnProjectionChanged()
        {
            IPropertyEntry? selection = FocusedEntry;
            if (selection != null)
            {
                selection.Selected(selection); // to regenerate the feedback display
                                               // and by passing selected as "previousSelected" parameter, they can only regenerate projection dependant feedback 
            }
        }

        private List<IPropertyEntry> GetSurfaceSpecificSubmenus(Face face, IView vw, GeoPoint touchingPoint)
        {
            Shell shell = face.Owner as Shell;
            List<IPropertyEntry> res = new List<IPropertyEntry>();
            // if (shell == null) return res;
            if (face.IsFillet())
            {
                // handling of a fillet: change radius or remove fillet, composed to a group
                HashSet<Face> connectedFillets = new HashSet<Face>();
                CollectConnectedFillets(face, connectedFillets);
                SelectEntry fch = new SelectEntry("MenuId.Fillet", true);
                fch.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected) feedback.FrontFaces.AddRange(connectedFillets.ToArray());
                    vw.Invalidate(PaintBuffer.DrawingAspect.Select, vw.DisplayRectangle);
                    return true;
                };
                DirectMenuEntry fr = new DirectMenuEntry("MenuId.Fillet.ChangeRadius");
                fr.ExecuteMenu = (frame) =>
                {
                    ParametricsRadiusAction pr = new ParametricsRadiusAction(connectedFillets.ToArray(), cadFrame, true, touchingPoint);
                    frame.SetAction(pr);
                    return true;
                };
                fr.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected) feedback.FrontFaces.AddRange(connectedFillets.ToArray());
                    vw.Invalidate(PaintBuffer.DrawingAspect.Select, vw.DisplayRectangle);
                    return true;
                };
                DirectMenuEntry fd = new DirectMenuEntry("MenuId.Fillet.Remove");
                fd.ExecuteMenu = (frame) =>
                {
                    Face[] involvedFaces = connectedFillets.ToArray();
                    Shell orgShell = involvedFaces[0].Owner as Shell;
                    if (orgShell != null)
                    {
                        RemoveFillet rf = new RemoveFillet(involvedFaces[0].Owner as Shell, new HashSet<Face>(involvedFaces));
                        Shell sh = rf.Result();
                        if (sh != null)
                        {
                            using (cadFrame.Project.Undo.UndoFrame)
                            {
                                sh.CopyAttributes(orgShell);
                                IGeoObjectOwner owner = orgShell.Owner;
                                owner.Remove(orgShell);
                                owner.Add(sh);
                            }
                        }
                    }
                    return true;
                };
                fd.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected) feedback.FrontFaces.AddRange(connectedFillets.ToArray());
                    vw.Invalidate(PaintBuffer.DrawingAspect.Select, vw.DisplayRectangle);
                    return true;
                };
                fch.Add(new IPropertyEntry[] { fr, fd });
                res.Add(fch);
            }
            IEnumerable<Face> connected = face.GetSameSurfaceConnected();
            if (shell != null)
            {
                List<Face> lconnected = new List<Face>(connected);
                lconnected.Add(face);
                BoundingBox ext = BoundingBox.EmptyBoundingBox;
                foreach (Face fc in connected)
                {
                    ext.MinMax(fc.GetExtent(0.0));
                }
                // maybe a full sphere, cone, cylinder or torus:
                // except for the sphere: position axis
                // except for the cone: change radius or diameter
                // for the cone: smaller and larger diameter
                // for cone and cylinder: total length
                if (face.Surface is CylindricalSurface || face.Surface is CylindricalSurfaceNP || face.Surface is ToroidalSurface)
                {
                    DirectMenuEntry mh = new DirectMenuEntry("MenuId.FeatureDiameter");
                    mh.ExecuteMenu = (frame) =>
                    {
                        ParametricsRadiusAction pr = new ParametricsRadiusAction(lconnected.ToArray(), cadFrame, false, touchingPoint);
                        frame.SetAction(pr);
                        return true;
                    };
                    mh.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected)
                        {
                            feedback.ShadowFaces.AddRange(lconnected.ToArray());
                            GeoObjectList arrow = FeedbackArrow.MakeLengthArrow(shell, lconnected.First(), lconnected.Last(), null, GeoVector.NullVector, touchingPoint, vw, FeedbackArrow.ArrowFlags.firstRed | FeedbackArrow.ArrowFlags.secondRed);
                            feedback.Arrows.AddRange(arrow);
                        }
                        feedback.Refresh();
                        return true;
                    };
                    res.Add(mh);
                }
                if (face.Surface is CylindricalSurface || face.Surface is CylindricalSurfaceNP || face.Surface is ConicalSurface)
                {
                    Line axis = null;

                    // the axis of the shell (see Shell.FeatureAxis) which contains this face
                    axis = shell.FeatureAxis.OfType<Line>().FirstOrDefault(l => l.UserData.GetData("CADability.AxisOf") is Face[] af && af.Contains(face));
                    if (axis == null)
                    {
                        if (face.Surface is ICylinder cyl) axis = cyl.Axis.Clip(ext);
                        if (face.Surface is ConicalSurface cone) axis = cone.AxisLine(face.Domain.Bottom, face.Domain.Top);
                        axis?.UserData.Add("CADability.AxisOf", lconnected.ToArray());
                    }
                    DirectMenuEntry mh = new DirectMenuEntry("MenuId.AxisPosition");
                    mh.ExecuteMenu = (frame) =>
                    {   // position the feature made by the faces of this axis, the axis is the reference on the moved part
                        Face[] axisFaces = axis.UserData.GetData("CADability.AxisOf") as Face[];
                        FeaturePart part = null;
                        try
                        {
                            if (shell.FeatureFromFaces(axisFaces, out IEnumerable<Face> featureFaces, out List<Face> connection, out bool isGap)
                                && AxisBelongsTo(axis, featureFaces))
                            {
                                part = FeaturePart.FromFaces(featureFaces, connection, isGap);
                            }
                        }
                        catch (Exception) { }
                        if (part == null)
                        {
                            cadFrame.UIService.ShowMessageBox(StringTable.GetString("Position.NoFeature"), StringTable.GetString("Constr.Position"), MessageBoxButtons.OK);
                            return true;
                        }
                        PositionAction pa = new PositionAction(part, axis);
                        frame.SetAction(pa);
                        return true;
                    };
                    mh.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected)
                        {
                            feedback.FrontFaces.AddRange(lconnected.ToArray());
                            feedback.Arrows.Add(Helper.ThickLines(axis));
                        }
                        feedback.Refresh();
                        return true;
                    };
                    if (axis != null) res.Add(mh);
                }
                IPropertyEntry? similarFaces = GetSimilarFacesMenu(face, vw);
                if (similarFaces != null) res.Add(similarFaces);
            }
            if (face.Surface is PlaneSurface pls)
            {
                // set this planar face as drawing plane
                DirectMenuEntry dp = new DirectMenuEntry("MenuId.SetDrawingPlane");
                dp.ExecuteMenu = (frame) =>
                {
                    Plane drawingPlane = pls.Plane;
                    GeoPoint2D loc = pls.PositionOf(pls.Plane.Location);
                    if (!face.Contains(ref loc, true))
                    {
                        drawingPlane.Location = pls.PointAt(pls.PositionOf(touchingPoint));
                    }
                    vw.Projection.DrawingPlane = drawingPlane;
                    vw.Invalidate(PaintBuffer.DrawingAspect.Background, vw.DisplayRectangle);
                    return true;
                };
                dp.IsSelected = (selected, frame) =>
                    {
                        feedback.Clear();
                        if (selected) feedback.FrontFaces.Add(face);
                        feedback.Refresh();
                        return true;
                    };
                res.Add(dp);
                if (shell != null)
                {
                    // try to find parallel outline edges to modify the distance
                    Edge[] outline = face.OutlineEdges;
                    for (int j = 0; j < outline.Length - 1; j++)
                    {
                        for (int k = j + 1; k < outline.Length; k++)
                        {
                            if (outline[j].Curve3D is Line l1 && outline[k].Curve3D is Line l2)
                            {
                                if (Precision.SameDirection(l1.StartDirection, l2.StartDirection, false))
                                {
                                    // two parallel outline lines, we could parametrize the distance
                                    Edge o1 = outline[j]; // capture the two edges
                                    Edge o2 = outline[k];
                                    DistanceResult distanceResult = DistanceCalculator.Calculate(l1, l2, pls.Normal ^ l1.StartDirection, touchingPoint);
                                    GeoPoint p1 = distanceResult.StartPoint, p2 = distanceResult.EndPoint;
                                    if (distanceResult.IsValid && (p1 | p2) > Precision.eps)
                                    {
                                        DirectMenuEntry mh = new DirectMenuEntry("MenuId.EdgeDistance");
                                        mh.ExecuteMenu = (frame) =>
                                        {
                                            ParametricsDistanceAction pd = new ParametricsDistanceAction(new Face[] { o2.OtherFace(face) }, new Face[] { o1.OtherFace(face) }, p2, p1, touchingPoint, cadFrame);
                                            cadFrame.SetAction(pd);
                                            return true;
                                        };
                                        mh.IsSelected = (selected, frame) =>
                                        {
                                            feedback.Clear();
                                            if (selected)
                                            {
                                                GeoObjectList fb = FeedbackArrow.MakeLengthArrow(shell, o1.Curve3D, o2.Curve3D, face, pls.Normal ^ l1.StartDirection, touchingPoint, vw, FeedbackArrow.ArrowFlags.secondRed);
                                                feedback.Arrows.AddRange(fb);
                                                feedback.FrontFaces.Add(o1.OtherFace(face));
                                                feedback.BackFaces.Add(o2.OtherFace(face));
                                            }
                                            feedback.Refresh();
                                            return true;
                                        };
                                        res.Add(mh);
                                        if (res.Count > 10) break;
                                    }
                                }
                            }
                        }
                    }
                }
                // still plane surface: Extrude this face
                // we also could extrude non planar faces, but this is more complex
                DirectMenuEntry extrudeFace = new DirectMenuEntry("MenuId.ExtrudeFace");
                extrudeFace.ExecuteMenu = (frame) =>
                {
                    cadFrame.SetAction(new ExtrudeFacesAction([face]));
                    return true;
                };
                extrudeFace.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected)
                    {
                        feedback.ShadowFaces.Add(face);
                    }
                    feedback.Refresh();
                    return true;
                };
                res.Add(extrudeFace);
                DirectMenuEntry rotateFace = new DirectMenuEntry("MenuId.Constr.Solid.FaceRotate"); // too bad, no icon yet, would be 160
                rotateFace.ExecuteMenu = (frame) =>
                {
                    frame.SetAction(new RotateFacesAction([face]));
                    return true;
                };
                rotateFace.IsSelected = (selected, frame) =>
                {
                    feedback.Clear();
                    if (selected)
                    {
                        feedback.ShadowFaces.Add(face);
                    }
                    feedback.Refresh();
                    return true;
                };
                res.Add(rotateFace);


            }
            // why does the face have to be planar in order to extrude it?
            // for the helical extrusion, we can ectrude all kind of faces
            DirectMenuEntry helixExtrudeFace = new DirectMenuEntry("MenuId.HelicalExtrude");
            helixExtrudeFace.ExecuteMenu = (frame) =>
            {
                cadFrame.SetAction(new HelicalExtrudeAction(face));
                return true;
            };
            helixExtrudeFace.IsSelected = (selected, frame) =>
            {
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.Add(face);
                }
                feedback.Refresh();
                return true;
            };
            res.Add(helixExtrudeFace);

            if (res.Count > 6)
            {
                List<IPropertyEntry> lm = new List<IPropertyEntry>();
                for (int i = 4; i < res.Count; i++)
                {
                    lm.Add(res[i]);
                }
                res.RemoveRange(4, lm.Count);
                SimplePropertyGroup subMenu = new SimplePropertyGroup("MenuId.More");
                subMenu.Add(lm.ToArray());
                res.Add(subMenu);
            }
            return res;
        }
        /// <summary>
        /// A group of menus, which add the cylindrical faces similar to <paramref name="face"/> to the current selection, one menu for each level of
        /// similarity, see <see cref="SimilarCylinders"/>. Returns null, if there are no similar faces.
        /// </summary>
        private IPropertyEntry? GetSimilarFacesMenu(Face face, IView vw)
        {
            List<SimilarCylinders.Level> levels = SimilarCylinders.Find(face);
            if (levels.Count == 0) return null;
            Face[] thisCylinder = Shell.ConnectedSameGeometryFaces(new Face[] { face }).ToArray();
            PickArea? pickArea = lastPickArea; // where the face was clicked, the menus of the single faces need it

            // the faces which would be added are displayed in a different way than the face we start with
            Func<bool, IFrame, bool> preview(SimilarCylinders.Level level) => (selected, frame) =>
            {
                feedback.Clear();
                if (selected)
                {
                    feedback.ShadowFaces.AddRange(thisCylinder);
                    feedback.FrontFaces.AddRange(level.Faces);
                }
                feedback.Refresh();
                return true;
            };

            SelectEntry similar = new SelectEntry("MenuId.SimilarFaces", true);
            similar.IsSelected = preview(levels[levels.Count - 1]); // all faces in question
            foreach (SimilarCylinders.Level level in levels)
            {
                string resourceId = "MenuId.SimilarFaces." + level.Criterion.ToString();
                DirectMenuEntry select = new DirectMenuEntry(resourceId);
                select.Label = StringTable.GetFormattedString(resourceId, level.Count);
                select.IsSelected = preview(level);
                select.ExecuteMenu = (frame) =>
                {   // keep the current selection and add the similar faces
                    GeoObjectList newSelection = new GeoObjectList(currentlySelected);
                    foreach (Face fc in level.Faces)
                    {
                        if (!currentlySelected.Contains(fc)) newSelection.Add(fc);
                    }
                    ComposeModellingEntries(newSelection, vw, pickArea);
                    return true;
                };
                similar.Add(select);
            }
            return similar;
        }

        private void CollectConnectedFillets(Face face, HashSet<Face> connectedFillets)
        {
            if (!connectedFillets.Contains(face))
            {
                connectedFillets.Add(face);
                if (face.Surface is ISurfaceOfArcExtrusion extrusion)
                {
                    foreach (Edge edge in face.OutlineEdges)
                    {
                        Face otherFace = edge.OtherFace(face);
                        if (otherFace.IsFillet() && otherFace.Surface is ISurfaceOfArcExtrusion otherExtrusion && Precision.IsEqual(extrusion.Radius, otherExtrusion.Radius))
                        {
                            // if (edge.Curve2D(face).DirectionAt(0.5).IsMoreHorizontal == extrusion.ExtrusionDirectionIsV && otherFace.Surface is ISurfaceOfArcExtrusion arcExtrusion)
                            {
                                CollectConnectedFillets(otherFace, connectedFillets);
                            }
                        }
                        else if (otherFace.Surface is SphericalSurface ss && Precision.IsEqual(ss.RadiusX, extrusion.Radius))
                        {
                            CollectConnectedFillets(otherFace, connectedFillets);
                        }
                    }
                }
                else if (face.Surface is SphericalSurface ss)
                {   // at a sphere a fillet might branch out
                    foreach (Edge edge in face.OutlineEdges)
                    {
                        Face otherFace = edge.OtherFace(face);
                        if (edge.IsTangentialEdge() && otherFace.IsFillet() && otherFace.Surface is ISurfaceOfArcExtrusion otherExtrusion && Precision.IsEqual(ss.RadiusX, otherExtrusion.Radius))
                        {
                            CollectConnectedFillets(otherFace, connectedFillets);
                        }

                    }
                }
            }
        }
        /// <summary>
        /// Handle keystrokes forwarded from propertyPage
        /// </summary>
        /// <param name="keyEventArgs"></param>
        private void OnPreProcessKeyDown(KeyEventArgs keyEventArgs)
        {
            if (ProcessEditKey(keyEventArgs))
            {
                keyEventArgs.Handled = true;
                keyEventArgs.SuppressKeyPress = true;
                return;
            }
            if (FocusedEntry is IHandleKey handleKey)
            {   // the selected item has priority to handle the keystroke
                if (handleKey.HandleKeyCommand(keyEventArgs))
                {
                    keyEventArgs.Handled = true;
                    keyEventArgs.SuppressKeyPress = true;
                }
            }
            if (!keyEventArgs.SuppressKeyPress)
            {
                ProcessShortcuts(keyEventArgs);
            }
        }

        /// <summary>
        /// Lets the shown entries (the first level entries and the opened sub entries) handle the shortcut.
        /// </summary>
        private bool ProcessShortcuts(KeyEventArgs keyEventArgs)
        {
            foreach (IPropertyEntry entry in entriesOnPage)
            {
                if (ProcessShortcut(entry, keyEventArgs)) return true;
            }
            return false;
        }

        private bool ProcessShortcut(IPropertyEntry propertyEntry, KeyEventArgs keyEventArgs)
        {
            if (propertyEntry is IHandleKey handleKey)
            {
                if (handleKey.HandleKeyCommand(keyEventArgs))
                {
                    keyEventArgs.Handled = true; // what about SuppressKeyPress?
                    return true;
                }
            }
            if (propertyEntry.Flags.HasFlag(PropertyEntryType.HasSubEntries) && propertyEntry.IsOpen)
            {
                for (int i = 0; i < propertyEntry.SubItems.Length; i++)
                {
                    if (ProcessShortcut(propertyEntry.SubItems[i], keyEventArgs)) return true;
                }
            }
            return false;
        }

        public bool OnCommand(string MenuId)
        {
            if ((cadFrame.UIService.ModifierKeys & Keys.Control) == Keys.Control)
            {
                Settings.GlobalSettings.SetValue("Action.RepeatConstruct", true);
            }
            else
            {
                Settings.GlobalSettings.SetValue("Action.RepeatConstruct", false);
            }

            if (MenuId.StartsWith(TemplateCommandPrefix) && mcpServer.templates.ContainsKey(MenuId.Substring(TemplateCommandPrefix.Length)))
            {   // a button of the "Templates" toolbar
                cadFrame.SetAction(new RpcTemplateAction(mcpServer, MenuId.Substring(TemplateCommandPrefix.Length)));
                return true;
            }
            switch (MenuId)
            {
                case "MenuId.Edit.Copy":
                    {
                        GeoObjectList toCopy = ResolveTargets().Copy;
                        if (toCopy.Count > 0) cadFrame.UIService.SetClipboardData(toCopy, true);
                    }
                    return true;
                case "MenuId.Object.Delete":
                    if (!modelligIsActive) return false;
                    DeleteSelection();
                    return true;
                case "MenuId.Edit.Cut":
                    {   // only objects, which may be modified as a whole, can be cut
                        GeoObjectList toCut = ResolveTargets().Modify;
                        if (toCut.Count > 0)
                        {
                            cadFrame.UIService.SetClipboardData(toCut, true);
                            using (cadFrame.Project.Undo.UndoFrame)
                            {
                                foreach (IGeoObject go in toCut)
                                {
                                    if (go.Owner is Model model) model.Remove(go);
                                }
                            }
                            Clear();
                        }
                    }
                    return true;
                case "MenuId.Edit.SelectAll":
                    {   // select all objects of the active model on the visible layers
                        IView vw = cadFrame.ActiveView;
                        HashSet<Layer>? visibleLayers = (vw is ModelView mv) ? new HashSet<Layer>(mv.GetVisibleLayers()) : null;
                        GeoObjectList all = new GeoObjectList();
                        foreach (IGeoObject go in vw.Model.AllObjects)
                        {
                            if (visibleLayers == null || go.Layer == null || visibleLayers.Contains(go.Layer)) all.Add(go);
                        }
                        if (all.Count > 0) ComposeModellingEntries(all, vw, null);
                        else Clear();
                    }
                    return true;
                case "MenuId.Edit.Paste":
                    Clear();
                    object data = Frame.UIService.GetClipboardData(typeof(GeoObjectList));
                    if (data is GeoObjectList l)
                    {
                        if (l != null && l.Count > 0)
                            using (Frame.Project.Undo.UndoFrame)
                            {
                                for (int i = 0; i < l.Count; ++i)
                                {
                                    l[i] = Frame.Project.PrepareForPaste(l[i]); // may replace the object, e.g. a face that shares its edges
                                    Frame.ActiveView.Model.Add(l[i]);
                                }
                            }
                        if (l != null) ComposeModellingEntries(l, cadFrame.ActiveView, null);
                    }
                    else
                    {
                        data = Frame.UIService.GetClipboardData(typeof(string));
                        // check for RPC code
                        if (data is string jsonrpc && jsonrpc.Contains("\"params\"") && jsonrpc.Contains("{") && jsonrpc.Contains("}")
                            && jsonrpc.Contains("\"jsonrpc\"") && jsonrpc.Contains("\"id\"") && jsonrpc.Contains("\"method\""))
                        {   // this is a strong indicator of a rpc code in the clipboard
                            if (Frame.UIService.ShowMessageBox(StringTable.GetString("RpcCode.Execute"), "ShapeIt", MessageBoxButtons.YesNo) == DialogResult.Yes)
                            {
                                mcpServer.ProcessText(jsonrpc);
                            }
                        }
                    }
                    return true;
                case "MenuId.ShowHidden":
                    ShowHiddenObjects();
                    HiddenObjectsChanged();
                    return true;
                case "MenuId.Edit.Undo": // handled here instead of by the project, because it may hide or show objects
                    Frame.Project.Undo.UndoLastStep();
                    HiddenObjectsChanged();
                    UpdatePathEntriesAfterUndo();
                    return true;
                case "MenuId.Edit.Redo":
                    Frame.Project.Undo.RedoLastStep();
                    HiddenObjectsChanged();
                    UpdatePathEntriesAfterUndo();
                    return true;
                case "MenuId.Object.Move":
                    {
                        if (!TryGetModifiableSelection(out GeoObjectList targets)) return true; // never modify edges, faces of shells etc.
                        Frame.SetAction(new MoveObjects(targets));
                        Clear();
                    }
                    return true;
                case "MenuId.Object.Distance":
                    {   // the selected object is the first object, everything else is selected in the action
                        SelectedFeature selected = SelectedFeature.Find(ResolveTargets().Copy, lastClickObjects.Where(currentlySelected.Contains),
                            lastClickPickArea, cadFrame.ActiveView.Model);
                        Clear();
                        Frame.SetAction(new ObjectDistanceAction(selected.Feature, selected.OtherObjects));
                    }
                    return true;
                case "MenuId.Object.Rotate":
                    {
                        if (!TryGetModifiableSelection(out GeoObjectList targets)) return true; // never modify edges, faces of shells etc.
                        Frame.SetAction(new RotateObjectsAction(targets));
                        Clear();
                    }
                    return true;
                case "MenuId.Object.Scale":
                    {
                        if (!TryGetModifiableSelection(out GeoObjectList targets)) return true; // never modify edges, faces of shells etc.
                        Frame.SetAction(new ScaleObjects(targets));
                        Clear();
                    }
                    return true;
                case "MenuId.Object.Reflect":
                    {
                        if (!TryGetModifiableSelection(out GeoObjectList targets)) return true; // never modify edges, faces of shells etc.
                        Frame.SetAction(new ReflectObjectsAction(targets));
                        Clear();
                    }
                    return true;
                case "MenuId.Copy.Matrix":
                    {
                        if (!TryGetModifiableSelection(out GeoObjectList targets)) return true; // never modify edges, faces of shells etc.
                        Frame.SetAction(new CopyMatrixObjects(targets));
                        Clear();
                    }
                    return true;
                case "MenuId.Copy.Circular":
                    {
                        if (!TryGetModifiableSelection(out GeoObjectList targets)) return true; // never modify edges, faces of shells etc.
                        Frame.SetAction(new CopyCircularObjects(targets));
                        Clear();
                    }
                    return true;
                case "MenuId.Align.Left":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.AlignLeft(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.Align.Hcenter":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.AlignHcenter(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.Align.Right":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.AlignRight(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.Align.Top":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.AlignTop(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.Align.Vcenter":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.AlignVcenter(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.Align.Center":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.AlignCenter(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.Align.Bottom":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.AlignBottom(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.Space.Down":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.SpaceDown(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.Space.Across":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.SpaceAcross(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.Same.Width":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.SameWidth(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.Same.Height":
                    {
                        if (TryGetModifiableSelection(out GeoObjectList targets)) PositionObjects.SameHeight(targets, Frame.ActiveView.Projection, Frame.Project);
                    }
                    return true;
                case "MenuId.RPCDialog":
#if !AVALONIA
                    if (mcpServerForm == null || mcpServerForm.IsDisposed)
                    {
                        mcpServerForm = new MCPServerForm(mcpServer);
                        mcpServerForm.Text = $"MCP Server — localhost:{mcpHttpServer?.Port ?? 0}";
                        mcpServerForm.FormClosed += (_, __) => mcpServerForm = null;
                        mcpServerForm.Show();
                    }
                    else
                    {
                        mcpServerForm.Show();
                        mcpServerForm.Activate();
                    }
#else
                    if (mcpServerWindow == null)
                    {
                        mcpServerWindow = new MCPServerWindow(mcpServer);
                        mcpServerWindow.Title = $"MCP Server — localhost:{mcpHttpServer?.Port ?? 0}";
                        mcpServerWindow.Closed += (_, __) => mcpServerWindow = null;
                        mcpServerWindow.Show();
                    }
                    else
                    {
                        mcpServerWindow.Show();
                        mcpServerWindow.Activate();
                    }
#endif
                    return true;
                case "MenuId.RPCTemplate":
                    Clear();
                    SetRpcTemplateEntries();
                    return true;
                default: return false;
            }
        }

        /// <summary>Prefix of the menu ids of the templates: "RpcTemplate.Run.&lt;template name&gt;" starts the template.</summary>
        internal const string TemplateCommandPrefix = "RpcTemplate.Run.";

        /// <summary>The menu id that starts a template, e.g. from the "Templates" toolbar.</summary>
        public static string TemplateMenuId(string templateName) => TemplateCommandPrefix + templateName;

        /// <summary>
        /// Raised when templates were added or replaced: the front ends set the buttons of their "Templates" toolbar
        /// to <see cref="TemplateToolbarIds"/>.
        /// </summary>
        public event System.Action? TemplatesChanged;

        // the template files read so far, in this order (startup and "Load templates"): they group the templates
        private readonly List<TemplateFile> templateFiles = new List<TemplateFile>();
        // the drop-down menus of the groups currently in the menu resource
        private readonly HashSet<string> templateGroupPopups = new HashSet<string>();
        private string[] templateToolbarIds = Array.Empty<string>();
        // the templates as they were read from a file: one that is not here, or was replaced by a recording of the
        // same name, was recorded in this session and is what "Save templates" writes
        private readonly Dictionary<string, List<JsonElement>> loadedTemplates = new Dictionary<string, List<JsonElement>>();

        private void RememberLoaded(IEnumerable<string> names)
        {
            foreach (string name in names)
            {
                if (mcpServer.templates.TryGetValue(name, out List<JsonElement>? items)) loadedTemplates[name] = items;
            }
        }

        /// <summary>The templates recorded in this session, i.e. not as they were read from a template file.</summary>
        private List<KeyValuePair<string, List<JsonElement>>> SessionTemplates()
            => mcpServer.templates.Where(t => !loadedTemplates.TryGetValue(t.Key, out List<JsonElement>? loaded) || !ReferenceEquals(loaded, t.Value)).ToList();

        /// <summary>
        /// The buttons of the "Templates" toolbar, ordered by label: the menu id of a template, or of the drop-down
        /// button of a file with several templates (see <see cref="TemplateLibrary.ToolbarEntries"/>).
        /// </summary>
        public string[] TemplateToolbarIds() => templateToolbarIds;

        /// <summary>
        /// Makes the templates known as commands: their icon (the template's own or a generic one) for toolbar and
        /// template list, their label and description for tooltips. Files with several templates become drop-down
        /// menus. Then the front ends rebuild the toolbar.
        /// </summary>
        private void RefreshTemplateCommands()
        {
            foreach (string name in mcpServer.templates.Keys)
            {
                string menuId = TemplateMenuId(name);
                SvgIconRegistry.Set(menuId, mcpServer.GetTemplateIcon(name) ?? TemplateIcon.Generic);
                StringTable.AddString(StringTable.ActiveLanguage, menuId, StringTable.Category.label, mcpServer.GetTemplateLabel(name) ?? name);
                string? description = mcpServer.GetTemplateDescription(name);
                if (description != null) StringTable.AddString(StringTable.ActiveLanguage, menuId, StringTable.Category.info, description);
            }
            string language = TemplateTranslations.CurrentLanguage;
            List<TemplateToolbarEntry> entries = TemplateLibrary.ToolbarEntries(mcpServer.templates.Keys, templateFiles,
                name => mcpServer.GetTemplateLabel(name) ?? name, file => mcpServer.templateTranslations.FileLabel(file.Id, language) ?? file.Label);
            HashSet<string> popups = new HashSet<string>();
            foreach (TemplateToolbarEntry entry in entries)
            {
                if (entry.GroupId == null) continue;
                popups.Add(entry.GroupId);
                MenuResource.SetDynamicPopup(entry.GroupId, entry.Templates.Select(TemplateMenuId).ToArray());
                // the drop-down button shows the file's icon until a template was chosen, then that template's
                SvgIconRegistry.Set(entry.GroupId, entry.GroupIcon ?? mcpServer.GetTemplateIcon(entry.Templates[0]) ?? TemplateIcon.Generic);
                StringTable.AddString(StringTable.ActiveLanguage, entry.GroupId, StringTable.Category.label, entry.Label);
            }
            foreach (string gone in templateGroupPopups.Where(id => !popups.Contains(id)).ToList()) MenuResource.SetDynamicPopup(gone, Array.Empty<string>());
            templateGroupPopups.Clear();
            templateGroupPopups.UnionWith(popups);
            templateToolbarIds = entries.Select(e => e.GroupId ?? TemplateMenuId(e.Templates[0])).ToArray();
            TemplatesChanged?.Invoke();
        }

        private void SetRpcTemplateEntries()
        {
            subEntries.Clear(); // build a new list of modelling properties
            activeHotspots.Clear(); // something in the selection of objects has changed. Remove all hotspots
            feedback.hotSpots.Clear();
            feedback.Refresh();

            DirectMenuEntry loadTemplatesFromFile = new DirectMenuEntry("RpcTemplate.LoadFromFile");
            loadTemplatesFromFile.ExecuteMenu = (frame) =>
            {
                int filterIndex = 1;
                if (frame.UIService.ShowOpenFileDlg("Templates", StringTable.GetString("MCPServer.OpenTemplateFile"), StringTable.GetString("MCPServer.Template.Filter"), ref filterIndex, out string fileName) == DialogResult.OK)
                {
                    try
                    {
                        TemplateFile read = TemplateLibrary.ReadFile(fileName, mcpServer.templates, mcpServer.templateTranslations);
                        templateFiles.Add(read);
                        RememberLoaded(read.Names);
                    }
                    catch (Exception ex)
                    {
                        frame.UIService.ShowMessageBox(fileName + ": " + ex.Message, StringTable.GetString("RpcTemplate.LoadProblems"), MessageBoxButtons.OK);
                        return true;
                    }
                    mcpServer.OnTemplatesChanged(); // icons, toolbar
                    SetRpcTemplateEntries(); // to refresh with new templates in the list
                }
                return true;
            };
            loadTemplatesFromFile.IsSelected = (selected, frame) =>
            {
                return true;
            };
            subEntries.Add(loadTemplatesFromFile);

            if (mcpServer.templates.Count > 0)
            {
                DirectMenuEntry SaveTemplatesToFile = new DirectMenuEntry("RpcTemplate.SaveToFile");
                SaveTemplatesToFile.ExecuteMenu = (frame) =>
                {
                    // Only the templates recorded in this session: the loaded ones are in their files already, and
                    // writing them again would make the new file take them over from their groups at the next start.
                    List<KeyValuePair<string, List<JsonElement>>> toSave = SessionTemplates();
                    if (toSave.Count == 0)
                    {
                        frame.UIService.ShowMessageBox(StringTable.GetString("RpcTemplate.NothingToSave"), StringTable.GetString("RpcTemplate.SaveToFile"), MessageBoxButtons.OK);
                        return true;
                    }
                    int filterIndex = 1;
                    // proposed in the folder loaded at startup, so that what is saved there comes back next time,
                    // under a name not taken yet, so that an earlier file is not overwritten by accident
                    string fileName = IOPath.Combine(TemplateLibrary.UserDirectory, "Templates.json");
                    for (int n = 2; File.Exists(fileName); n++) fileName = IOPath.Combine(TemplateLibrary.UserDirectory, $"Templates {n}.json");
                    if (frame.UIService.ShowSaveFileDlg("Templates", StringTable.GetString("MCPServer.SaveTemplateFile"), StringTable.GetString("MCPServer.Template.Filter"), ref filterIndex, ref fileName) == DialogResult.OK)
                    {
                        using var fileStream = File.Create(fileName);
                        using var writer = new Utf8JsonWriter(fileStream, new JsonWriterOptions { Indented = true });

                        writer.WriteStartObject();
                        writer.WritePropertyName("templates");
                        writer.WriteStartArray();
                        foreach (var item in toSave)
                        {
                            writer.WriteStartObject();

                            writer.WriteString("name", item.Key);

                            writer.WritePropertyName("items");
                            writer.WriteStartArray();

                            for (int i = 0; i < item.Value.Count; i++)
                            {
                                item.Value[i].WriteTo(writer);
                            }

                            writer.WriteEndArray();
                            writer.WriteEndObject();
                        }
                        writer.WriteEndArray();
                        writer.WriteEndObject();
                        // from now on they come from this file, as they will after the next start
                        List<string> names = toSave.Select(t => t.Key).ToList();
                        templateFiles.Add(new TemplateFile(IOPath.GetFileNameWithoutExtension(fileName), IOPath.GetFileNameWithoutExtension(fileName), null, names));
                        RememberLoaded(names);
                        mcpServer.OnTemplatesChanged();
                    }
                    return true;
                }
            ;
                SaveTemplatesToFile.IsSelected = (selected, frame) =>
                {
                    return true;
                };
                subEntries.Add(SaveTemplatesToFile);

                SelectEntry templates = new SelectEntry("MenuId.RPCTemplate", true);
                subEntries.Add(templates);
                foreach (var item in mcpServer.templates)
                {
                    string? templateLabel = mcpServer.GetTemplateLabel(item.Key);
                    string? templateDescription = mcpServer.GetTemplateDescription(item.Key);
                    string resourceId;
                    if (templateDescription != null)
                        resourceId = "@" + templateLabel + "@" + templateDescription;
                    else resourceId = "@" + templateLabel;
                    if (templateLabel != null)
                    {
                        DirectMenuEntry templateMenu = new DirectMenuEntry(resourceId);
                        templateMenu.LabelText = templateLabel;
                        templateMenu.IconId = TemplateMenuId(item.Key);
                        templateMenu.ExecuteMenu = (frame) =>
                        {
                            frame.SetAction(new RpcTemplateAction(mcpServer, item.Key));
                            return true;
                        };
                        templateMenu.IsSelected = (selected, frame) =>
                        {
                            return true;
                        };
                        templates.Add(templateMenu);
                    }
                }
                templates.IsOpen = true;
            }



            IPropertyPage pp = propertyPage;
            if (pp != null) ShowEntries(pp);
        }

        public bool OnUpdateCommand(string MenuId, CommandState CommandState)
        {
            if (MenuId.StartsWith(TemplateCommandPrefix))
            {
                CommandState.Enabled = mcpServer.templates.ContainsKey(MenuId.Substring(TemplateCommandPrefix.Length));
                return true;
            }
            if (templateGroupPopups.Contains(MenuId))
            {   // the drop-down button of a template file
                CommandState.Enabled = true;
                return true;
            }
            switch (MenuId)
            {
                case "MenuId.Edit.Paste":
                    CommandState.Enabled = Frame.UIService.HasClipboardData(typeof(GeoObjectList));
                    return true;
                case "MenuId.Edit.Copy": // copying to the clipboard doesn't modify the selected objects
                    CommandState.Enabled = modelligIsActive && ResolveTargets().Copy.Count > 0;
                    return true;
                case "MenuId.Object.Delete":
                    CommandState.Enabled = modelligIsActive && ResolveTargets().CanDelete;
                    return true;
                case "MenuId.Object.Reflect":
                case "MenuId.Object.Scale":
                case "MenuId.Object.Rotate":
                case "MenuId.Object.Move":
                case "MenuId.Copy.Matrix":
                case "MenuId.Copy.Circular":
                case "MenuId.Align.Hcenter":
                case "MenuId.Align.Vcenter":
                case "MenuId.Align.Center":
                    // only free model objects may be modified, never the curve of an edge or a face of a shell
                    CommandState.Enabled = modelligIsActive && ResolveTargets().Modify.Count > 0;
                    return true;
                case "MenuId.Align.Left":
                case "MenuId.Align.Right":
                case "MenuId.Align.Top":
                case "MenuId.Align.Bottom":
                case "MenuId.Same.Width":
                case "MenuId.Same.Height":
                    CommandState.Enabled = modelligIsActive && ResolveTargets().Modify.Count > 1;
                    return true;
                case "MenuId.Edit.Cut":
                    CommandState.Enabled = modelligIsActive && ResolveTargets().Modify.Count > 0;
                    return true;
                case "MenuId.Object.Distance":
                case "MenuId.Edit.SelectAll":
                    CommandState.Enabled = modelligIsActive;
                    return true;
                case "MenuId.Space.Down":
                case "MenuId.Space.Across":
                    CommandState.Enabled = modelligIsActive && ResolveTargets().Modify.Count > 2;
                    return true;
                default: return false;
            }
        }

        public void OnSelected(MenuWithHandler selectedMenu, bool selected)
        {
            throw new NotImplementedException();
        }

        internal GeoObjectList SelectedObjects
        {
            get
            {
                return new GeoObjectList(ResolveTargets().Modify);
            }
        }

        /// <summary>
        /// Replaces the selection by <paramref name="objects"/>, as if the user had selected them with the mouse.
        /// Used by CADability through <see cref="CADability.Actions.ISelectionAction"/>, e.g. to select the parts of an exploded path.
        /// </summary>
        internal void SetSelection(GeoObjectList? objects)
        {
            if (objects == null || objects.Count == 0) Clear();
            else ComposeModellingEntries(objects, cadFrame.ActiveView, null);
        }

        /// <summary>
        /// Clears the selection, see <see cref="SetSelection"/>.
        /// </summary>
        internal void ClearSelection() => Clear();

        /// <summary>
        /// The objects which general modifications apply to: declared by the focused entry of this property page
        /// or by the next of its parent entries, which declares targets (see <see cref="SelectEntry.Targets"/>).
        /// When no entry declares targets, all selected objects are the targets, if they all reside directly in the model.
        /// This is the only place, where toolbar, main menu, keyboard, clipboard and mouse dragging get their objects from.
        /// </summary>
        private SelectionTargets ResolveTargets()
        {
            if (currentlySelected.Count == 0) return SelectionTargets.None;
            if (propertyPage == null) return SelectionTargets.None; // another action is running, the selection is not shown
            IPropertyEntry? pe = FocusedEntry;
            while (pe != null && pe != this)
            {
                if (pe is SelectEntry se && se.Targets != null) return se.Targets;
                pe = FindParent(this, pe);
            }
            return SelectionTargets.For(currentlySelected);
        }

        /// <summary>
        /// The objects which can be dragged with the mouse: the free model objects of the focused entry, which are moved,
        /// or the objects which are copied, when the entry allows it (a face or a feature). Empty for an edge.
        /// </summary>
        private GeoObjectList DragTargets(out bool dragCopies)
        {
            SelectionTargets targets = ResolveTargets();
            dragCopies = targets.Modify.Count == 0 && targets.DragCopies;
            if (targets.Modify.Count > 0) return targets.Modify;
            if (dragCopies) return targets.Copy;
            return new GeoObjectList();
        }

        /// <summary>
        /// The free model objects of the focused entry as targets of a general modification (move, rotate, reflect, align, ...).
        /// Returns false, when there are none: e.g. an edge or a face of a solid has the focus.
        /// </summary>
        private bool TryGetModifiableSelection(out GeoObjectList targets)
        {
            targets = ResolveTargets().Modify;
            return targets.Count > 0;
        }

        /// <summary>
        /// Executes the "Delete" command: the focused entry or its parents up to the entry, which declares the targets,
        /// may handle the delete key themselves (an entry showing "[[Del]]" as its shortcut, e.g. "Remove" of a feature).
        /// Otherwise the free model objects of the targets are removed from the model.
        /// </summary>
        /// <returns>true, if something was deleted or the deletion was handled by an entry</returns>
        private bool DeleteSelection()
        {
            IPropertyEntry? pe = FocusedEntry;
            while (pe != null && pe != this)
            {
                if (pe is IHandleKey handleKey && handleKey.HandleKeyCommand(new KeyEventArgs(Keys.Delete))) return true;
                if (pe is SelectEntry se && se.Targets != null) break; // this entry declares the targets, its parents describe other objects
                pe = FindParent(this, pe);
            }
            GeoObjectList toDelete = ResolveTargets().Modify;
            if (toDelete.Count == 0) return false;
            RemoveFromModel(toDelete);
            return true;
        }

        /// <summary>
        /// Removes the free model objects <paramref name="objects"/> from their model (one undo step) and clears the selection.
        /// </summary>
        private void RemoveFromModel(GeoObjectList objects)
        {
            using (cadFrame.Project.Undo.UndoFrame)
            {
                foreach (IGeoObject go in objects)
                {
                    if (go.Owner is Model model) model.Remove(go);
                }
            }
            Clear();
        }

        private enum EditKey { None, Delete, Copy, Cut }

        private static EditKey GetEditKey(Keys keyData)
        {
            Keys code = (Keys)((int)keyData & 0xFFFF);
            Keys modifiers = keyData & (Keys.Control | Keys.Shift | Keys.Alt);
            if (code == Keys.Delete && modifiers == Keys.None) return EditKey.Delete;
            if (code == Keys.C && modifiers == Keys.Control) return EditKey.Copy;
            if (code == Keys.X && modifiers == Keys.Control) return EditKey.Cut;
            return EditKey.None;
        }

        /// <summary>
        /// The objects the Delete key, Ctrl+C and Ctrl+X apply to. Unlike <see cref="ResolveTargets"/> (used by the menu commands)
        /// only the focused entry itself counts, its parents are not considered:
        /// <list type="bullet">
        /// <item>no entry has the focus: all selected objects</item>
        /// <item>an entry of objects has the focus (e.g. "2 solids" or a single "solid" inside of it): its objects</item>
        /// <item>any other entry, e.g. a property of an object or a menu entry: nothing</item>
        /// </list>
        /// </summary>
        private SelectionTargets KeyTargets()
        {
            IPropertyEntry? pe = FocusedEntry;
            if (pe == null) return SelectionTargets.For(currentlySelected);
            if (pe is SelectEntry se && se.Targets != null) return se.Targets;
            return SelectionTargets.None;
        }

        /// <summary>
        /// Handles the Delete key, Ctrl+C and Ctrl+X for the objects of the focused entry (see <see cref="KeyTargets"/>).
        /// Only free model objects are deleted, copied or cut: for a face or an edge of a solid nothing happens, without asking.
        /// When there are no such objects, a visible entry, which shows this key as its shortcut (e.g. "Remove [[Del]]" of a feature), executes it.
        /// </summary>
        /// <returns>true, if the key was consumed, also when nothing was done: then no other handler (e.g. a menu shortcut)
        /// applies it to other objects</returns>
        private bool ProcessEditKey(KeyEventArgs keyEventArgs)
        {
            EditKey editKey = GetEditKey(keyEventArgs.KeyData);
            if (editKey == EditKey.None) return false;
            if (!modelligIsActive || propertyPage == null || currentlySelected.Count == 0) return false;
            GeoObjectList targets = KeyTargets().Modify;
            if (targets.Count > 0)
            {
                switch (editKey)
                {
                    case EditKey.Copy:
                        cadFrame.UIService.SetClipboardData(targets, true);
                        break;
                    case EditKey.Cut:
                        cadFrame.UIService.SetClipboardData(targets, true);
                        RemoveFromModel(targets);
                        break;
                    case EditKey.Delete:
                        RemoveFromModel(targets);
                        break;
                }
                return true;
            }
            ProcessShortcuts(keyEventArgs);
            return true;
        }

        private static bool AllFreeModelObjects(IEnumerable<IGeoObject> objects) => objects.Any() && objects.All(SelectionTargets.IsFreeModelObject);

    }
}
