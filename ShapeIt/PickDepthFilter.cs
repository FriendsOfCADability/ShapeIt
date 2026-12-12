using CADability;
using CADability.Attribute;
using CADability.GeoObject;
using System;
using System.Collections.Generic;
using System.Linq;

namespace ShapeIt
{
    /// <summary>
    /// Finds the objects under the mouse cursor for the selection: with a single click only what is visible
    /// from the current view, i.e. edges and curves which are not hidden behind a face.
    /// </summary>
    public static class PickDepthFilter
    {
        /// <summary>
        /// The distance (in world units) an edge or curve may lie behind the frontmost face under the cursor and still
        /// be regarded as visible. It only has to cover the triangulation and rounding errors, e.g. for the edges
        /// bounding the face itself. It must not depend on the zoom factor of the view.
        /// </summary>
        public static double DepthTolerance(Model model)
        {
            return Math.Max(model.Extent.Size * 1e-3, Precision.eps);
        }

        /// <summary>
        /// The precision passed to <see cref="IGeoObject.Position"/> when determining the depth of the objects under the cursor.
        /// </summary>
        public static double PositionPrecision(Model model)
        {
            return Math.Max(model.Extent.Size * 1e-4, Precision.eps);
        }

        /// <summary>
        /// Returns the objects under the cursor. With <paramref name="multiple"/> (a selection rectangle) all faces, curves
        /// and edges in the <paramref name="pickArea"/> are returned. Otherwise (a single click) the frontmost face or curve
        /// and the closest edge or curve, but edges and curves only if they are not hidden behind the frontmost face.
        /// </summary>
        public static GeoObjectList ObjectsUnderCursor(Model model, Projection.PickArea pickArea, HashSet<Layer> visibleLayers, bool multiple, bool onlyInside)
        {
            HashSet<IGeoObject> objects = new HashSet<IGeoObject>();
            PickMode pm = multiple ? PickMode.onlyEdges : PickMode.singleEdge; // singleEdge also returns free curves
            GeoObjectList edges = model.GetObjectsFromRect(pickArea, visibleLayers, pm, null); // all edges under the cursor
            pm = multiple ? PickMode.children : PickMode.singleChild;
            GeoObjectList facesAndCurves = model.GetObjectsFromRect(pickArea, visibleLayers, pm, null); // the faces, curves or text objects under the cursor
            // an edge or curve may be behind a face. In this case we don't want to select it, except for a rectangle selection
            if (multiple)
            {
                objects.UnionWith(facesAndCurves);
                objects.UnionWith(edges);
            }
            else
            {
                double precision = PositionPrecision(model);
                double delta = DepthTolerance(model); // the accepted offset when an edge is not behind a face
                double zMin = double.MaxValue;
                foreach (IGeoObject go in facesAndCurves)
                {
                    double z = go.Position(pickArea.FrontCenter, pickArea.Direction, precision);
                    if (z < zMin) zMin = z;
                }
                foreach (IGeoObject go in edges)
                {
                    double z = go.Position(pickArea.FrontCenter, pickArea.Direction, precision);
                    if (z < zMin + delta) objects.Add(go); // only add those edges which are in front of the faces
                }
                foreach (IGeoObject go in facesAndCurves)
                {
                    if (go is Face) objects.Add(go); // the face which was hit is already checked in its z position and cannot be hidden by an edge
                    else
                    {
                        double z = go.Position(pickArea.FrontCenter, pickArea.Direction, precision);
                        if (z < zMin + delta) objects.Add(go);
                    }
                }
            }
            if (onlyInside)
            {
                objects = new HashSet<IGeoObject>(objects.Where(go => go.HitTest(pickArea, true)));
            }
            return new GeoObjectList(objects);
        }
    }
}
