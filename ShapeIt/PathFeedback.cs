using CADability;
using CADability.GeoObject;
using System;
using System.Collections.Generic;
using System.Linq;
using ArcDistance = CADability.ParametricPath.ArcDistance;
using Path = CADability.GeoObject.Path;

namespace ShapeIt
{
    /// <summary>
    /// Dimension arrows and highlighted curves for the modification of a path, used by the menu entries and by the actions
    /// <see cref="PathDistanceAction"/> and <see cref="PathRadiusAction"/>
    /// </summary>
    internal static class PathFeedback
    {
        /// <summary>
        /// The dimension of the distance of two lines or arcs. The dimension line is outside of the path at the side of the <paramref name="touchingPoint"/>.
        /// </summary>
        public static GeoObjectList DistanceArrow(ParametricPath parametricPath, int first, int second, ArcDistance arcDistance, GeoPoint touchingPoint, IView vw, FeedbackArrow.ArrowFlags flags)
        {
            if (!parametricPath.TryGetDistance(first, second, arcDistance, out _, out GeoVector direction)) return new GeoObjectList();
            Path path = parametricPath.Path;
            GeoVector side = (path.GetPlane().Normal ^ direction).Normalized;
            List<GeoPoint> points = new List<GeoPoint>(path.Vertices);
            points.AddRange(path.Curves.OfType<Ellipse>().Select(e => e.PointAt(0.5)));
            GeoPoint center = new GeoPoint(points.ToArray());
            if (touchingPoint.IsValid && (touchingPoint - center) * side < 0) side = -side;
            GeoPoint outside = points.OrderByDescending(p => (p - center) * side).First();
            return FeedbackArrow.MakePlanarLengthArrow(MeasurePoint(path.Curve(first), arcDistance, -direction, side), MeasurePoint(path.Curve(second), arcDistance, direction, side),
                direction, side, outside, vw, flags);
        }

        private static GeoPoint MeasurePoint(ICurve curve, ArcDistance arcDistance, GeoVector direction, GeoVector side)
        {
            if (curve is Ellipse arc) return arcDistance == ArcDistance.Overall ? arc.Center + arc.MajorRadius * direction : arc.Center;
            return (curve.EndPoint - curve.StartPoint) * side > 0 ? curve.EndPoint : curve.StartPoint;
        }

        /// <summary>The dimension of the radius of an arc</summary>
        public static GeoObjectList RadiusArrow(ParametricPath parametricPath, int arc, IView vw)
        {
            Ellipse ellipse = (Ellipse)parametricPath.Path.Curve(arc);
            return FeedbackArrow.MakeRadiusArrow(ellipse.Center, ellipse.PointAt(0.5), vw);
        }

        /// <summary>Thick clones of some curves of the path</summary>
        public static GeoObjectList Curves(ParametricPath parametricPath, IEnumerable<int> indices)
        {
            return Helper.ThickCurvesFromCurves(indices.Select(i => parametricPath.Path.Curve(i)));
        }

        /// <summary>
        /// Finds the curve of the path under the mouse cursor
        /// </summary>
        /// <returns>The index of the curve in <see cref="ParametricPath.Path"/> or -1</returns>
        public static int CurveUnderCursor(ParametricPath parametricPath, Projection.PickArea pickArea, out GeoPoint touchingPoint)
        {
            int index = parametricPath.GetClosestCurve(new Axis(pickArea.FrontCenter, pickArea.Direction), out touchingPoint);
            if (index >= 0 && !(parametricPath.Path.Curve(index) as IGeoObject)!.HitTest(pickArea, false)) return -1;
            return index;
        }
    }
}
