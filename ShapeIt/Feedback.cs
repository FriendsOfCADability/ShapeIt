using CADability;
using CADability.Attribute;
using CADability.Curve2D;
using CADability.GeoObject;
using CADability.Substitutes;
using MathNet.Numerics.LinearAlgebra.Factorization;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace ShapeIt
{
    internal class Feedback
    {
        private IView view;
        private Dictionary<IGeoObject, Layer> originalLayers = new Dictionary<IGeoObject, Layer>(); // for transparent objects to make them opaque again when the feedback is cleared
        public GeoObjectList FrontFaces = new GeoObjectList(); // List of front faces for distance for feedback
        public GeoObjectList BackFaces = new GeoObjectList(); // List of back faces for distance for feedback
        public GeoObjectList ShadowFaces = new GeoObjectList(); // List of faces, usually the result of an operation, displayed as a transparent overlay
        public GeoObjectList CreatedObjects = new GeoObjectList(); // List of objects created by the action, displayed in the action's color (see CreatedObjectsColor), slightly transparent
        public GeoObjectList SelectedObjects = new GeoObjectList(); // List of selected objects to be displayed, when a entry is selected, displayed as brim
        public GeoObjectList Arrows = new GeoObjectList(); // List of highlighted objects to be displayed, when a entry is selected
        public Rectangle selectionRectangle = Rectangle.Empty;
        public List<IHotSpot> hotSpots = new List<IHotSpot>();
        public IHotSpot selectedHotSpot;
        public bool HideHotSpots; // while a hotspot is dragged, the hotspots would hide what is under the cursor

        private IPaintTo3DList frontFacesDisplayList = null;
        private IPaintTo3DList backFacesDisplayList = null;
        private IPaintTo3DList shadowFacesDisplayList = null;
        private IPaintTo3DList createdObjectsDisplayList = null;
        private IPaintTo3DList selectedObjectsDisplayList = null;
        private IPaintTo3DList arrowsDisplayList = null;
        private int handleSize;
        private Color handleColor;

        Color frontColor, backColor, selectColor, shadowColor;
        // Color and transparency for the CreatedObjects list. The action sets CreatedObjectsColor to the
        // color of its chosen attribute; the alpha (0..255) makes the not-yet-final shape a bit transparent.
        Layer transparent; // a temporary transparent layer, used to make the original objects transparent while the action is running
        public Color CreatedObjectsColor = Color.LightBlue;
        public int CreatedObjectsAlpha = 210;
        // When true, the CreatedObjects are painted in their own colors (the attributes carried by the objects)
        // instead of the single CreatedObjectsColor override. Used e.g. by ReflectObjectsAction, whose preview
        // are mirrored clones that should keep the colors of their originals.
        public bool CreatedObjectsOwnColor = false;
        // Optional 2D icon drawn at a point, lying in a given plane (so it is drawn with the normal projection),
        // but at a fixed on-screen size regardless of the zoom. The curves are defined in pixel units; in
        // OnRepaint they are turned into GeoObjects in the plane and scaled so that one 2D unit == one screen
        // pixel. This can render any symbol (crosshair, arrows, ...), see SetIcon / SetCrosshair.
        private List<ICurve2D> iconCurves;
        private GeoPoint iconLocation;
        private GeoVector iconDirX, iconDirY; // two orthonormal directions spanning the icon plane (unless iconFacesViewer)
        private bool iconFacesViewer; // when true the plane directions are taken from the current view, so the icon always faces the viewer
        public double CrosshairDiameterPixels = 8.0;
        public Feedback()
        {
            frontColor = Color.LightGreen;
            backColor = Color.PaleVioletRed;
            selectColor = Color.LightPink;
            shadowColor = Color.Yellow;
            transparent = new Layer("TransparentForAction");
            transparent.Transparency = 128;
        }
        public void Attach(IView vw)
        {
            if (view != null) Detach();
            view = vw;
            vw.SetPaintHandler(PaintBuffer.DrawingAspect.Select, OnRepaint);
            handleSize = view.Canvas.Frame.GetIntSetting("Select.HandleSize", 3); // Größe der Handles
            handleColor = view.Canvas.Frame.GetColorSetting("Select.HandleColor", Color.DarkBlue); // die Farbe für die Handles
        }
        public void Detach()
        {
            view.RemovePaintHandler(PaintBuffer.DrawingAspect.Select, OnRepaint);
            using (SuspendUndo())
            {
                foreach (var lgo in originalLayers)
                {
                    SetLayer(lgo.Key, lgo.Value);
                    if (lgo.Key.Owner is IGeoObject owner) SetLayer(owner, lgo.Value); // in case of a shell
                }
            }
        }

        /// <summary>
        /// Hiding and showing only moves objects to a hidden layer and back for the time of the action. Undo steps
        /// for that would come between the user's real steps, and undoing a "show" would hide the object again.
        /// </summary>
        private IDisposable? SuspendUndo()
        {
            return view?.Canvas?.Frame?.Project?.Undo.Suspend();
        }

        private void SetLayer(IGeoObject go, Layer l)
        {
            go.Layer = l;
            //if (go.OwnedItems != null) for (int i = 0; i < go.OwnedItems.Length; ++i) SetLayer(go.OwnedItems[i], l);
            go.Modify(ModOp.Identity); // force the object to be redrawn with the new layer
        }
        public void Show(params IGeoObject[] objects)
        {
            using IDisposable? noUndo = SuspendUndo();
            foreach (IGeoObject go in objects)
            {
                if (originalLayers.TryGetValue(go, out Layer? layer))
                {
                    originalLayers.Remove(go);
                    if (go.Owner is IGeoObject owner) owner.Layer = layer; // in case of a shell
                    else go.Layer = layer;
                }
            }
        }
        public void Hide(params IGeoObject[] objects)
        {
            using IDisposable? noUndo = SuspendUndo();
            foreach (IGeoObject go in objects)
            {
                if (!originalLayers.ContainsKey(go))
                {
                    originalLayers.Add(go, go.Layer);
                    Layer layer = view.Canvas.Frame.Project.LayerList.CreateOrFind("CADability.Visible");
                    if (view is ModelView mv) mv.SetLayerVisibility(layer, false);
                    if (go.Owner is IGeoObject owner) owner.Layer = layer; // in case of a shell
                    else go.Layer = layer;
                }
            }
        }
        public void Clear()
        {
            FrontFaces.Clear();
            BackFaces.Clear();
            ShadowFaces.Clear();
            CreatedObjects.Clear();
            SelectedObjects.Clear();
            Arrows.Clear();
            // hotSpots are not cleared here: they reflect the opened property entries (e.g. the control points of a BSpline)
            // and are managed by ModellingPropertyEntries. Entries call Clear() when they are (de)selected, which happens
            // right after a click on the tree button opened the control points, and would hide them again.
            // selectedHotSpot = null;
            // reset the display lists, so they will be recreated when the next OnRepaintSelect is called
            frontFacesDisplayList = null;
            backFacesDisplayList = null;
            shadowFacesDisplayList = null;
            createdObjectsDisplayList = null;
            selectedObjectsDisplayList = null;
            arrowsDisplayList = null;
        }

        /// <summary>
        /// Updates the color of the CreatedObjects list and repaints. Only the color override is rebuilt,
        /// the geometry is reused, so this is cheap enough to call live while the user picks a color.
        /// </summary>
        public void SetCreatedObjectsColor(Color color)
        {
            CreatedObjectsColor = color;
            createdObjectsDisplayList = null; // force the display list to be rebuilt with the new color
            if (view != null) Refresh();
        }

        /// <summary>
        /// Shows an icon at <paramref name="location"/>, lying in the plane perpendicular to
        /// <paramref name="normal"/>. The 2D curves are given in pixel units; the icon keeps a fixed screen
        /// size regardless of the zoom and can represent any symbol. If <paramref name="normal"/> is the null
        /// vector the icon instead faces the viewer (billboard): its plane is taken from the current view
        /// projection, so it is always seen from the front, from any perspective.
        /// </summary>
        public void SetIcon(IEnumerable<ICurve2D> curves2D, GeoPoint location, GeoVector normal)
        {
            if (curves2D == null) { ClearIcon(); return; }
            iconCurves = new List<ICurve2D>(curves2D);
            iconLocation = location;
            iconFacesViewer = Precision.IsNullVector(normal);
            if (!iconFacesViewer)
            {
                normal.Normalized.ArbitraryNormals(out GeoVector dirX, out GeoVector dirY);
                iconDirX = dirX.Normalized;
                iconDirY = dirY.Normalized;
            }
        }

        public void ClearIcon()
        {
            iconCurves = null;
        }

        /// <summary>
        /// Convenience over <see cref="SetIcon"/>: a crosshair (a circle plus two lines reaching slightly
        /// beyond it, <see cref="CrosshairDiameterPixels"/> across) at <paramref name="center"/>, lying in the
        /// plane perpendicular to <paramref name="normal"/> (e.g. the rotation plane).
        /// </summary>
        public void SetCrosshair(GeoPoint center, GeoVector normal)
        {
            double r = 0.5 * CrosshairDiameterPixels;
            double ext = 1.4 * r; // the two lines extend a bit beyond the circle
            List<ICurve2D> curves = new List<ICurve2D>
            {
                new Circle2D(GeoPoint2D.Origin, r),
                new Line2D(new GeoPoint2D(-ext, 0.0), new GeoPoint2D(ext, 0.0)),
                new Line2D(new GeoPoint2D(0.0, -ext), new GeoPoint2D(0.0, ext)),
            };
            SetIcon(curves, center, normal);
        }

        public void ClearCrosshair() => ClearIcon();

        // Draws the current icon in its plane, scaled so that its pixel-unit 2D curves span the intended number
        // of screen pixels. We always use parallel projection, so WorldToDeviceFactor is uniform across the view
        // and a single scale factor (world units per pixel) yields the wanted size everywhere. The 2D curves are
        // turned into GeoObjects via ICurve2D.MakeGeoObject and drawn through their own PaintTo3D (no direct
        // primitive calls); a fine paint precision keeps pixel-sized arcs/circles smooth.
        private void PaintIcon(IPaintTo3D paintTo3D, IView vw)
        {
            if (iconCurves == null || iconCurves.Count == 0) return;
            double pixelToWorld = 1.0 / vw.Projection.WorldToDeviceFactor; // world units per screen pixel
            GeoVector dirX, dirY;
            if (iconFacesViewer)
            {
                // billboard: use the screen-aligned world directions of the current view so the icon always
                // faces the viewer (upright and unforeshortened), independent of how the model is rotated
                Plane projPlane = vw.Projection.ProjectionPlane;
                dirX = projPlane.DirectionX;
                dirY = projPlane.DirectionY;
            }
            else
            {
                dirX = iconDirX;
                dirY = iconDirY;
            }
            Plane pl = new Plane(iconLocation, dirX, dirY);
            ModOp scale = ModOp.Scale(iconLocation, pixelToWorld);
            double oldPrecision = paintTo3D.Precision;
            paintTo3D.Precision = 0.02 * pixelToWorld; // ~0.02 px, fine enough for smooth arcs at this size
            paintTo3D.SetColor(handleColor);
            paintTo3D.SetLineWidth(null);
            paintTo3D.SetLinePattern(null);
            foreach (ICurve2D c2d in iconCurves)
            {
                IGeoObject go = c2d.MakeGeoObject(pl);
                if (go == null) continue;
                go.Modify(scale); // the curves are in pixel units; scale so one 2D unit == one screen pixel
                go.PaintTo3D(paintTo3D);
            }
            paintTo3D.Precision = oldPrecision;
        }

        public void Refresh()
        {
            // in den Frame ein CancellationTokenSource einbauen, mit EnableCancellation() starten
            // mit ThrowIfCancellationRequested abbrechen
            // hier Face für Face/Shell/Solid mit PreCalcTriangulation abbrechbar berechnen 
            // Invalidate muss als this.BeginInvoke(() => control.Invalidate()); implementiert werden 
            //double precision = view.Projection.WorldToDeviceFactor;
            //view.Canvas.Frame
            view.Invalidate(PaintBuffer.DrawingAspect.Select, view.DisplayRectangle);
            view.Invalidate(PaintBuffer.DrawingAspect.Drawing, view.DisplayRectangle);
        }

        private void OnRepaint(Rectangle IsInvalid, IView view, IPaintTo3D PaintToSelect)
        {
            // save the state of PaintToSelect
            PaintToSelect.PushState();
            bool oldSelect = PaintToSelect.SelectMode;
            bool pse = PaintToSelect.PaintSurfaceEdges;

            PaintToSelect.UseZBuffer(true);
            PaintToSelect.Blending(true);
            // if the display lists are null, regenerate them
            // PaintToSelect.PaintSurfaceEdges = false;

            if (selectedObjectsDisplayList == null)
            {
                PaintToSelect.OpenList("selected-objects");
                PaintToSelect.SetColor(selectColor, 1); // switch on color override with this color
                foreach (IGeoObject go in SelectedObjects)
                {
                    go.PaintTo3D(PaintToSelect);
                }
                selectedObjectsDisplayList = PaintToSelect.CloseList();
                PaintToSelect.SetColor(selectColor, -1);
            }
            if (shadowFacesDisplayList == null)
            {
                PaintToSelect.OpenList("shadow-faces");
                PaintToSelect.SetColor(Color.FromArgb(128, shadowColor), 1);
                foreach (IGeoObject go in ShadowFaces)
                {
                    go.PaintTo3D(PaintToSelect);
                }
                shadowFacesDisplayList = PaintToSelect.CloseList();
                PaintToSelect.SetColor(shadowColor, -1);
            }
            if (frontFacesDisplayList == null)
            {
                PaintToSelect.OpenList("front-faces");
                PaintToSelect.SetColor(frontColor, 1);
                foreach (IGeoObject go in FrontFaces)
                {
                    go.PaintTo3D(PaintToSelect);
                }
                frontFacesDisplayList = PaintToSelect.CloseList();
                PaintToSelect.SetColor(frontColor, -1);
            }

            if (backFacesDisplayList == null)
            {
                PaintToSelect.OpenList("back-faces");
                PaintToSelect.SetColor(backColor, 1);
                foreach (IGeoObject go in BackFaces)
                {
                    go.PaintTo3D(PaintToSelect);
                }
                backFacesDisplayList = PaintToSelect.CloseList();
                PaintToSelect.SetColor(backColor, -1);
            }
            if (createdObjectsDisplayList == null)
            {   // objects being created by the action, shown in the action's chosen color, a bit transparent
                PaintToSelect.OpenList("created-objects");
                if (CreatedObjectsOwnColor)
                {   // paint each object in its own color (from its attributes), no override
                    PaintToSelect.SetColor(Color.Black); // fallback for objects that carry no own color (ColorDef == null)
                    foreach (IGeoObject go in CreatedObjects)
                    {
                        go.PaintTo3D(PaintToSelect);
                    }
                    createdObjectsDisplayList = PaintToSelect.CloseList();
                }
                else
                {
                    PaintToSelect.SetColor(Color.FromArgb(CreatedObjectsAlpha, CreatedObjectsColor), 1);
                    foreach (IGeoObject go in CreatedObjects)
                    {
                        go.PaintTo3D(PaintToSelect);
                    }
                    createdObjectsDisplayList = PaintToSelect.CloseList();
                    PaintToSelect.SetColor(CreatedObjectsColor, -1);
                }
            }
            PaintToSelect.SetColor(Color.Black); // color to display the arrows an text. objects should have ColorDef==null, so they don't set the color
            if (arrowsDisplayList == null)
            {   // no color override, we use actual colors of the objects
                // Text is triangulated: the glyph display lists must exist before the arrow list is opened,
                // because they cannot be created inside an open list. PaintToOpenGLModern ignores
                // non-triangulated text while recording a display list.
                foreach (IGeoObject go in Arrows)
                {
                    go.PrePaintTo3D(PaintToSelect);
                }
                PaintToSelect.OpenList("arrow-objects");
                PaintToSelect.SetColor(Color.Black); // in case of no color specified
                foreach (IGeoObject go in Arrows)
                {
                    go.PaintTo3D(PaintToSelect);
                }
                arrowsDisplayList = PaintToSelect.CloseList();
            }

            // show the display lists            
            // a small amount to the front
            ModOp toViewer = ModOp.Translate(-2 * PaintToSelect.Precision * view.Projection.Direction);
            PaintToSelect.PushMultModOp(toViewer);
            if (shadowFacesDisplayList != null) PaintToSelect.List(shadowFacesDisplayList);
            toViewer = ModOp.Translate(-4 * PaintToSelect.Precision * view.Projection.Direction);
            PaintToSelect.PopModOp();
            PaintToSelect.PushMultModOp(toViewer);
            if (frontFacesDisplayList != null) PaintToSelect.List(frontFacesDisplayList);
            if (backFacesDisplayList != null) PaintToSelect.List(backFacesDisplayList);
            if (createdObjectsDisplayList != null) PaintToSelect.List(createdObjectsDisplayList);
            PaintToSelect.SelectMode = true;
            if (selectedObjectsDisplayList != null) PaintToSelect.SelectedList(selectedObjectsDisplayList, 6);// width of the brim
            PaintToSelect.SelectMode = false;
            PaintToSelect.PopModOp();
            // even more to the front to clearly show the domension lines
            toViewer = ModOp.Translate(-6 * PaintToSelect.Precision * view.Projection.Direction);
            PaintToSelect.PushMultModOp(toViewer);
            if (arrowsDisplayList != null) PaintToSelect.List(arrowsDisplayList);
            PaintIcon(PaintToSelect, view);

            // restore the state of PaintToSelect
            PaintToSelect.PopModOp();
            PaintToSelect.SelectMode = oldSelect;
            PaintToSelect.PaintSurfaceEdges = pse;
            PaintToSelect.PopState();

            if (!selectionRectangle.IsEmpty)
            {
                Color bckgnd = view.Canvas.Frame.GetColorSetting("Colors.Background", Color.AliceBlue);
                Color infocolor;
                if (bckgnd.GetBrightness() > 0.5) infocolor = Color.Black;
                else infocolor = Color.White;

                PaintToSelect.SetColor(infocolor);
                PaintToSelect.Line2D(selectionRectangle.Left, selectionRectangle.Bottom, selectionRectangle.Right, selectionRectangle.Bottom);
                PaintToSelect.Line2D(selectionRectangle.Right, selectionRectangle.Bottom, selectionRectangle.Right, selectionRectangle.Top);
                PaintToSelect.Line2D(selectionRectangle.Right, selectionRectangle.Top, selectionRectangle.Left, selectionRectangle.Top);
                PaintToSelect.Line2D(selectionRectangle.Left, selectionRectangle.Top, selectionRectangle.Left, selectionRectangle.Bottom);

            }
            // The hotspots are drawn last and without depth test: the 2d squares lie at a fixed depth, which is
            // behind the (thick) highlighted curves, which are moved towards the viewer. They are filled, so they
            // remain visible on top of a thick highlighted curve.
            PaintToSelect.PushState();
            PaintToSelect.UseZBuffer(false);
            // the selected hotspot (the one of the focused property entry) is only shown, when it is one of the
            // displayed hotspots, and painted last, so that it is on top of the others
            foreach (IHotSpot hsp in HideHotSpots ? new List<IHotSpot>() : hotSpots)
            {
                if (hsp != selectedHotSpot) PaintHotspot(PaintToSelect, view.Projection.ProjectF(hsp.GetHotspotPosition()), false);
            }
            if (!HideHotSpots && selectedHotSpot != null && hotSpots.Contains(selectedHotSpot))
            {
                PaintHotspot(PaintToSelect, view.Projection.ProjectF(selectedHotSpot.GetHotspotPosition()), true);
            }
            PaintToSelect.PopState();
        }

        /// <summary>
        /// Paints a hotspot as a filled square with an outline in the handle color. The others are filled with white,
        /// the selected hotspot is larger and filled with the handle color, so it can be distinguished even on
        /// low resolution screens, where the small white square hardly shows.
        /// </summary>
        private void PaintHotspot(IPaintTo3D paintTo3D, PointF pf, bool selected)
        {
            int x = (int)pf.X, y = (int)pf.Y;
            int size = selected ? handleSize + 2 : handleSize;
            paintTo3D.SetColor(selected ? handleColor : Color.White);
            paintTo3D.FillRect2D(new PointF(x - size, y - size), new PointF(x + size + 1, y + size + 1));
            PaintTo3D.PaintHandle(paintTo3D, pf, size, handleColor);
        }
    }
}
