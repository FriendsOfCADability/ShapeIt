using CADability;
using CADability.GeoObject;
using System;
using System.Collections.Generic;
using System.Linq;
using Feature = ShapeIt.ObjectDistanceAction.Feature;
using Point = CADability.GeoObject.Point;

namespace ShapeIt
{
    /// <summary>
    /// Determines the clicked part (point, curve, segment of a path, edge, axis or face) of an object which has been selected before an
    /// action starts. The position of the click is described by the beam in the model, so the view may have been changed since then.
    /// </summary>
    public class SelectedFeature
    {
        /// <summary>The clicked part, null if it is not known, e.g. for a solid selected by a rectangle</summary>
        public readonly Feature? Feature;
        /// <summary>The other selected objects of the model, without the owner of <see cref="Feature"/></summary>
        public readonly IGeoObject[] OtherObjects;

        private SelectedFeature(Feature? feature, IEnumerable<IGeoObject> objects)
        {
            Feature = feature;
            OtherObjects = objects.Where(o => o != feature?.Owner).ToArray();
        }

        /// <summary>
        /// Finds the clicked part of the selected objects
        /// </summary>
        /// <param name="selected">The selected objects: objects of the model, faces or the curves of edges</param>
        /// <param name="clicked">What was found under the cursor by the last click. More specific than <paramref name="selected"/>, when a solid is selected</param>
        /// <param name="pickArea">The pick area of the last click, null if the objects were not selected by a single click</param>
        /// <param name="model">The model with the objects</param>
        public static SelectedFeature Find(IEnumerable<IGeoObject> selected, IEnumerable<IGeoObject> clicked, Projection.PickArea? pickArea, Model model)
        {
            List<IGeoObject> parts = selected.ToList();
            List<IGeoObject> underCursor = clicked.ToList();
            Face[] faces = parts.Concat(underCursor).OfType<Face>().ToArray();
            IGeoObject? Owner(IGeoObject go) => ObjectDistanceAction.ModelObject(go.Owner is Edge edge ? edge : go, faces);
            List<IGeoObject> objects = parts.Select(Owner).OfType<IGeoObject>().Distinct().ToList();

            Feature? feature = null;
            if (pickArea != null)
            {
                bool IsSelected(IGeoObject go) => parts.Contains(go) || (Owner(go) is IGeoObject owner && parts.Contains(owner))
                    || (AxisOf(go) is Face[] axisOf && axisOf.Any(parts.Contains));
                // a selected feature of a solid is a copy, which is not in the model. Then only the click counts
                feature = Closest(underCursor.Where(go => objects.Count == 0 || IsSelected(go)), Owner, pickArea, PickDepthFilter.PositionPrecision(model));
            }
            if (feature == null && parts.Count == 1 && Owner(parts[0]) is IGeoObject single) feature = WithoutClick(parts[0], single);
            return new SelectedFeature(feature, objects);
        }

        private static Face[]? AxisOf(IGeoObject go) => go.Owner is Edge ? null : go.UserData.GetData("CADability.AxisOf") as Face[];

        /// <summary>
        /// The most specific part under the cursor: points, axes, edges and curves, faces
        /// </summary>
        private static Feature? Closest(IEnumerable<IGeoObject> clicked, Func<IGeoObject, IGeoObject?> ownerOf, Projection.PickArea pickArea, double precision)
        {
            GeoPoint eye = pickArea.FrontCenter;
            GeoVector direction = pickArea.Direction;
            // the distance to the cursor: inside the pick area it is not more than 1 horizontally and vertically
            double Distance(GeoPoint p)
            {
                GeoPoint inUnitBox = pickArea.ToUnitBox * p;
                return 2 * Math.Sqrt((inUnitBox.x - 0.5) * (inUnitBox.x - 0.5) + (inUnitBox.y - 0.5) * (inUnitBox.y - 0.5));
            }
            List<(int rank, Feature feature, double distance, double depth)> found = new List<(int, Feature, double, double)>();
            void Add(int rank, object measured, IGeoObject owner, GeoPoint p)
            {
                double distance = Distance(p);
                // the object may have been modified since the click
                if (distance <= 1.5) found.Add((rank, new Feature(measured, owner, p), distance, Geometry.LinePar(eye, direction, p)));
            }
            foreach (IGeoObject go in clicked)
            {
                IGeoObject? owner = ownerOf(go);
                if (owner == null) continue;
                if (go is Point point) Add(0, new Vertex(point.Location), owner, point.Location);
                else if (go is ICurve curve)
                {
                    Edge? edge = go.Owner as Edge;
                    foreach (ICurve segment in curve.IsComposed ? curve.SubCurves : new[] { curve })
                    {
                        IEnumerable<GeoPoint> points = VisibleFeatures.ClosestPoints(segment, eye, direction);
                        // on a line parallel to the beam all points are equally close, the front end is meant
                        if (segment is Line line && Precision.SameDirection(line.StartDirection, direction, false)) points = new[] { line.StartPoint, line.EndPoint };
                        foreach (GeoPoint p in points) Add(AxisOf(go) != null ? 1 : 2, edge != null ? edge : segment, owner, p);
                    }
                }
                else if (go is Face face)
                {
                    double depth = face.Position(eye, direction, precision);
                    if (depth == double.MaxValue) continue;
                    GeoPoint p = VisibleFeatures.TouchingPoint(face, eye, direction, depth);
                    if (p.IsValid) found.Add((3, new Feature(face, owner, p), 0.0, depth));
                }
            }
            if (found.Count == 0) return null;
            int best = found.Min(f => f.rank);
            found.RemoveAll(f => f.rank != best);
            // at (almost) the same position on the screen, e.g. the front and back side of a circle seen from the side, the front one is meant
            double closest = found.Min(f => f.distance);
            return found.Where(f => f.distance <= closest + 0.2).OrderBy(f => f.depth).First().feature;
        }

        /// <summary>
        /// Lines, points and planar faces don't need the position of the click, because the connection to other objects is unambiguous
        /// </summary>
        private static Feature? WithoutClick(IGeoObject part, IGeoObject owner)
        {
            switch (part)
            {
                case Point point: return new Feature(new Vertex(point.Location), owner, point.Location);
                case Line line: return new Feature(line.Owner is Edge edge ? edge : line, owner, line.PointAt(0.5));
                case Face face when face.Surface is PlaneSurface: return new Feature(face, owner, face.Surface.PointAt(face.Domain.GetCenter()));
                default: return null;
            }
        }
    }
}
