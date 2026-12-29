using CADability;
using CADability.Attribute;
using CADability.GeoObject;
using CADability.Substitutes;
using System;
using System.Collections.Generic;
using System.Linq;
using Feature = ShapeIt.ObjectDistanceAction.Feature;
using Point = CADability.GeoObject.Point;

namespace ShapeIt
{
    /// <summary>
    /// Finds the points, curves, edges, axes and faces under the cursor which are really visible. The visibility is checked at the
    /// touching point of each feature and not only once for the whole object: an edge may be partially hidden, or only one of its two
    /// end points may be visible.
    /// </summary>
    public class VisibleFeatures
    {
        private readonly Model model;
        private readonly Projection projection;
        private readonly double x, y; // the cursor position in window coordinates
        private readonly int pickRadius;
        private readonly HashSet<Layer> visibleLayers;
        private readonly GeoPoint eye; // the beam under the cursor
        private readonly GeoVector direction;
        private readonly Face[] faces; // all faces close to the cursor, visible or not
        private readonly double depthTolerance, positionPrecision;

        private VisibleFeatures(Model model, Projection projection, double x, double y, int pickRadius, HashSet<Layer> visibleLayers)
        {
            this.model = model;
            this.projection = projection;
            this.x = x;
            this.y = y;
            this.pickRadius = pickRadius;
            this.visibleLayers = visibleLayers;
            depthTolerance = PickDepthFilter.DepthTolerance(model);
            positionPrecision = PickDepthFilter.PositionPrecision(model);
            Projection.PickArea center = Area(x, y, 0.5);
            eye = center.FrontCenter;
            direction = center.Direction;
            // a bit more than the pick radius, because the visibility is also checked in the corners of the pick area
            faces = model.GetObjectsFromRect(Area(x, y, 1.5 * pickRadius + 1), visibleLayers, PickMode.onlyFaces, null).OfType<Face>().ToArray();
        }

        /// <summary>
        /// The visible features at the cursor position (<paramref name="x"/>, <paramref name="y"/>), the most specific first: points, axes,
        /// edges and curves, faces. Features of the same kind are sorted by their distance to the cursor.
        /// </summary>
        /// <param name="visibleLayers">Objects on other layers are ignored, an empty set means: all layers are visible</param>
        public static IEnumerable<Feature> UnderCursor(Model model, Projection projection, double x, double y, int pickRadius, HashSet<Layer> visibleLayers)
        {
            return new VisibleFeatures(model, projection, x, y, pickRadius, visibleLayers).Find();
        }

        private Projection.PickArea Area(double cx, double cy, double radius)
        {
            return projection.GetPickSpace(new RectangleF((float)(cx - radius), (float)(cy - radius), (float)(2 * radius), (float)(2 * radius)));
        }

        private double PixelDistance(GeoPoint p)
        {
            PointF onScreen = projection.ProjectF(p);
            double dx = onScreen.X - x, dy = onScreen.Y - y;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        private double Depth(GeoPoint p) => Geometry.LinePar(eye, direction, p);

        private IEnumerable<Feature> Find()
        {
            List<(int rank, object measured, IGeoObject owner, GeoPoint point)> found = new List<(int, object, IGeoObject, GeoPoint)>();
            void AddVertex(object measured, IGeoObject owner, GeoPoint p)
            {   // adjacent edges have a common vertex
                if (!found.Any(f => f.rank == 0 && f.owner == owner && Precision.IsEqual(f.point, p))) found.Add((0, measured, owner, p));
            }

            Projection.PickArea pickArea = Area(x, y, pickRadius);
            IEnumerable<IGeoObject> objects = model.GetObjectsFromRect(pickArea, visibleLayers, PickMode.children, null).Cast<IGeoObject>()
                .Concat(model.GetObjectsFromRect(pickArea, visibleLayers, PickMode.onlyEdges, null).Cast<IGeoObject>());
            foreach (IGeoObject geoObject in objects)
            {
                Edge? edge = geoObject.Owner as Edge;
                IGeoObject? owner = ObjectDistanceAction.ModelObject(edge != null ? edge : geoObject, faces);
                if (owner == null) continue;
                if (geoObject is Point point) AddVertex(new Vertex(point.Location), owner, point.Location);
                else if (geoObject is ICurve curve)
                {
                    bool isAxis = edge == null && geoObject.UserData.ContainsData("CADability.AxisOf");
                    // the distance to a path or polyline is the distance to the clicked segment
                    foreach (ICurve segment in curve.IsComposed ? curve.SubCurves : new[] { curve })
                    {
                        object measured = edge != null ? edge : segment;
                        foreach (GeoPoint p in ClosePoints(segment)) found.Add((isAxis ? 1 : 2, measured, owner, p));
                        if (isAxis || segment.IsClosed) continue;
                        foreach (GeoPoint endPoint in new[] { segment.StartPoint, segment.EndPoint })
                        {
                            if (PixelDistance(endPoint) > pickRadius) continue;
                            Vertex? vertex = edge == null ? null : new[] { edge.Vertex1, edge.Vertex2 }.FirstOrDefault(v => v != null && Precision.IsEqual(v.Position, endPoint));
                            AddVertex(vertex ?? new Vertex(endPoint), owner, endPoint);
                        }
                    }
                }
            }
            // if several points have the same position on the screen (e.g. both ends of an edge parallel to the view direction), the front one is meant
            HashSet<object> done = new HashSet<object>();
            foreach (var candidate in found.OrderBy(f => f.rank).ThenBy(f => Math.Round(PixelDistance(f.point))).ThenBy(f => Depth(f.point)))
            {
                if (done.Contains(candidate.measured) || !IsVisible(candidate.point)) continue;
                done.Add(candidate.measured);
                yield return new Feature(candidate.measured, candidate.owner, candidate.point);
            }
            Feature? face = FrontFace();
            if (face != null) yield return face;
        }

        /// <summary>
        /// The frontmost face exactly under the cursor
        /// </summary>
        private Feature? FrontFace()
        {
            Face? front = null;
            double depth = double.MaxValue;
            foreach (Face face in faces)
            {
                double z = face.Position(eye, direction, positionPrecision);
                if (z >= depth) continue;
                depth = z;
                front = face;
            }
            if (front == null) return null;
            IGeoObject? owner = ObjectDistanceAction.ModelObject(front, faces);
            if (owner == null) return null;
            GeoPoint touchingPoint = TouchingPoint(front, eye, direction, depth);
            return touchingPoint.IsValid ? new Feature(front, owner, touchingPoint) : null;
        }

        /// <summary>
        /// The point where the beam hits the surface of the face
        /// </summary>
        /// <param name="depth">Where the beam hits the triangles of the face, see <see cref="IGeoObject.Position"/></param>
        internal static GeoPoint TouchingPoint(Face face, GeoPoint eye, GeoVector direction, double depth)
        {
            GeoPoint onTriangle = eye + depth * direction;
            GeoPoint[] ips = face.GetLineIntersection(eye, direction);
            // close to the outline the beam may hit the triangles, but not the surface
            return ips.Length > 0 ? ips.MinBy(p => p | onTriangle) : face.Surface.PointAt(face.Surface.PositionOf(onTriangle));
        }

        /// <summary>
        /// The points on the curve in the pick area with a (local) minimal distance to the beam, and its end points. There may be several
        /// points at the same position on the screen, e.g. on the front and on the back side of a circle seen from the side.
        /// </summary>
        private List<GeoPoint> ClosePoints(ICurve curve)
        {
            List<GeoPoint> res = new List<GeoPoint>();
            void Add(GeoPoint p)
            {
                if (p.IsValid && PixelDistance(p) <= 1.5 * pickRadius) res.Add(p); // the pick area is a square
            }
            if (!curve.IsClosed)
            {
                Add(curve.StartPoint);
                Add(curve.EndPoint);
            }
            foreach (GeoPoint p in ClosestPoints(curve, eye, direction)) Add(p);
            return res;
        }

        /// <summary>
        /// The points on the curve with a (local) minimal distance to the beam
        /// </summary>
        internal static List<GeoPoint> ClosestPoints(ICurve curve, GeoPoint eye, GeoVector direction)
        {
            List<GeoPoint> res = new List<GeoPoint>();
            double Distance(double u) => Geometry.DistPL(curve.PointAt(u), eye, direction);
            const int n = 48;
            int steps = curve is Line ? 1 : n;
            double[] dist = new double[steps + 1];
            for (int i = 0; i <= steps; i++) dist[i] = Distance((double)i / steps);
            for (int i = 0; i <= steps; i++)
            {
                if ((i > 0 && dist[i - 1] < dist[i]) || (i < steps && dist[i + 1] < dist[i])) continue;
                // the distance has a single minimum in this interval: golden section search
                double left = Math.Max(0.0, (i - 1.0) / steps), right = Math.Min(1.0, (i + 1.0) / steps);
                const double g = 0.6180339887498949;
                double u1 = right - g * (right - left), u2 = left + g * (right - left);
                double d1 = Distance(u1), d2 = Distance(u2);
                for (int k = 0; k < 40; k++)
                {
                    if (d1 < d2)
                    {
                        right = u2; u2 = u1; d2 = d1;
                        u1 = right - g * (right - left); d1 = Distance(u1);
                    }
                    else
                    {
                        left = u1; u1 = u2; d1 = d2;
                        u2 = left + g * (right - left); d2 = Distance(u2);
                    }
                }
                res.Add(curve.PointAt((left + right) / 2));
            }
            return res;
        }

        /// <summary>
        /// Is there no face in front of this point? A single beam is not reliable at the outline of a face: the triangles are not exact there and
        /// a beam exactly through an edge may miss the face. So the beams one pixel beside the point are also used:
        /// a visible edge is visible from at least one of its sides, and none of the beams hits a face far in front of the point.
        /// </summary>
        private bool IsVisible(GeoPoint p)
        {
            PointF onScreen = projection.ProjectF(p);
            // a steep face adjacent to the edge may also be in front of the point, when the beam is one pixel beside it
            double farInFront = Math.Max(5 * depthTolerance, 5 * projection.DeviceToWorldFactor);
            bool visible = false;
            // not horizontal and vertical, because there the beams would often run exactly along an edge
            foreach ((double dx, double dy) in new[] { (0.0, 0.0), (0.9, 0.4), (-0.4, 0.9), (-0.9, -0.4), (0.4, -0.9) })
            {
                Projection.PickArea area = Area(onScreen.X + dx, onScreen.Y + dy, 0.5);
                double depth = Geometry.LinePar(area.FrontCenter, area.Direction, p);
                double front = faces.Select(f => f.Position(area.FrontCenter, area.Direction, positionPrecision)).DefaultIfEmpty(double.MaxValue).Min();
                if (depth - front > farInFront) return false;
                if (depth - front <= depthTolerance) visible = true;
            }
            return visible;
        }
    }
}
