using CADability;
using CADability.GeoObject;
using System;
using System.Collections.Generic;
using System.Linq;
using ArcDistance = CADability.ParametricPath.ArcDistance;
using DistanceMode = CADability.ParametricPath.DistanceMode;
using Path = CADability.GeoObject.Path;

namespace ShapeIt
{
    /// <summary>
    /// Dimension arrows and highlighted curves for the modification of a path, used by the menu entries and by the actions
    /// <see cref="PathDistanceAction"/>, <see cref="PathRadiusAction"/>, <see cref="PathBandAction"/> and <see cref="PathCornerAction"/>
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
            GeoVector side = parametricPath.GetNormal(first, second) ^ direction;
            if (side.Length < 1e-3) side = vw.Projection.Direction ^ direction; // arcs with a common axis
            if (side.Length < 1e-3) return new GeoObjectList();
            side.Norm();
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

        private static FeedbackArrow.ArrowFlags MovingSides(bool firstMoves, bool secondMoves)
        {
            return (firstMoves ? FeedbackArrow.ArrowFlags.firstRed : FeedbackArrow.ArrowFlags.None) | (secondMoves ? FeedbackArrow.ArrowFlags.secondRed : FeedbackArrow.ArrowFlags.None);
        }

        /// <summary>
        /// Shows the two sides of the band and the dimension of its width
        /// </summary>
        /// <param name="toShow">The original or the modified path</param>
        /// <param name="band">The band in the original path</param>
        public static void AddBand(Feedback feedback, ParametricPath toShow, ParametricPath.Band band, DistanceMode mode, IView vw)
        {
            feedback.FrontFaces.AddRange(Curves(toShow, band.Second));
            feedback.BackFaces.AddRange(Curves(toShow, band.First));
            ParametricPath.Band current = toShow.GetBand(band.Second[0], band.SecondPoint);
            if (current == null) return;
            GeoVector direction = (current.SecondPoint - current.FirstPoint).Normalized;
            GeoVector side = toShow.GetNormal(band.Second[0]) ^ direction;
            feedback.Arrows.AddRange(FeedbackArrow.MakePlanarLengthArrow(current.FirstPoint, current.SecondPoint, direction, side, current.SecondPoint, vw,
                MovingSides(mode != DistanceMode.MoveSecond, mode != DistanceMode.MoveFirst)));
        }

        /// <summary>
        /// Shows the moving part of the path and the dimension of the length or the angle
        /// </summary>
        /// <param name="toShow">The original or the modified path</param>
        /// <param name="telescope">The position in the original path</param>
        public static void AddTelescope(Feedback feedback, ParametricPath toShow, ParametricPath.Telescope telescope, DistanceMode mode, IView vw)
        {
            if (mode != DistanceMode.MoveFirst) feedback.FrontFaces.AddRange(Curves(toShow, telescope.Second));
            if (mode != DistanceMode.MoveSecond) feedback.BackFaces.AddRange(Curves(toShow, telescope.First));
            Path path = toShow.Path;
            ICurve first = path.Curve(telescope.Segment[0]), last = path.Curve(telescope.Segment[telescope.Segment.Length - 1]);
            bool endMoves = mode == DistanceMode.Symmetric || (mode == DistanceMode.MoveSecond) == telescope.SecondAtEnd;
            bool startMoves = mode == DistanceMode.Symmetric || !endMoves;
            if (first is Ellipse arc)
            {
                double sweep = telescope.Segment.Sum(i => Math.Abs(((Ellipse)path.Curve(i)).SweepParameter));
                GeoVector normal = (arc.StartPoint - arc.Center) ^ arc.StartDirection;
                feedback.Arrows.AddRange(FeedbackArrow.MakePlanarAngleArrow(arc.Center, arc.StartPoint, normal, sweep, vw, MovingSides(startMoves, endMoves)));
            }
            else
            {
                GeoVector direction = first.StartDirection.Normalized;
                GeoVector side = toShow.GetNormal(telescope.Segment[0]) ^ direction;
                if (!toShow.IsPlanar)
                {   // there is no plane for the dimension, so it should be readable in this view
                    GeoVector inView = vw.Projection.Direction.Normalized ^ direction;
                    if (inView.Length > 1e-3) side = inView;
                }
                if (telescope.Opposite >= 0 && (path.Curve(telescope.Opposite).StartPoint - first.StartPoint) * side > 0) side = -side; // outside of the band
                feedback.Arrows.AddRange(FeedbackArrow.MakePlanarLengthArrow(first.StartPoint, last.EndPoint, direction, side, first.StartPoint, vw, MovingSides(startMoves, endMoves)));
            }
        }

        /// <summary>
        /// Shows the rotating line, the other line, the pivot and the dimension of the angle around the pivot
        /// </summary>
        /// <param name="toShow">The original or the modified path</param>
        /// <param name="angle">The angle in the original path</param>
        public static void AddLineAngle(Feedback feedback, ParametricPath toShow, ParametricPath.LineAngle angle, IView vw)
        {
            feedback.FrontFaces.AddRange(Curves(toShow, angle.Line));
            feedback.BackFaces.AddRange(Curves(toShow, new[] { angle.Reference }));
            feedback.FrontFaces.AddRange(Marks(toShow, new[] { angle.Pivot }, vw));
            ParametricPath.LineAngle current = toShow.GetLineAngle(angle.Line[0], angle.AtEnd);
            if (current == null || current.Value < 1e-6) return; // parallel lines: there is no arc for the dimension
            GeoVector normal = current.ReferenceDirection ^ current.LineDirection;
            if (Precision.IsNullVector(normal)) normal = toShow.GetNormal(angle.Line[0]); // 180°
            double radius = current.Arc.Length > 0 ? ((Ellipse)toShow.Path.Curve(current.Arc[0])).MajorRadius : 15 * vw.Projection.DeviceToWorldFactor;
            feedback.Arrows.AddRange(FeedbackArrow.MakePlanarAngleArrow(current.Pivot, current.Pivot + radius * current.ReferenceDirection.Normalized, normal, current.Value, vw,
                FeedbackArrow.ArrowFlags.secondRed));
        }

        /// <summary>Thick clones of some curves of the path</summary>
        public static GeoObjectList Curves(ParametricPath parametricPath, IEnumerable<int> indices)
        {
            return Helper.ThickCurvesFromCurves(indices.Select(i => parametricPath.Path.Curve(i)));
        }

        /// <summary>Small circles around the corners, see <see cref="ParametricPath.GetCorners"/></summary>
        public static GeoObjectList CornerMarks(ParametricPath parametricPath, IEnumerable<int> corners, IView vw)
        {
            return Marks(parametricPath, corners.Select(parametricPath.GetCornerPoint), vw);
        }

        private static GeoObjectList Marks(ParametricPath parametricPath, IEnumerable<GeoPoint> points, IView vw)
        {
            Plane plane = parametricPath.IsPlanar ? parametricPath.Path.GetPlane() : vw.Projection.ProjectionPlane;
            return Helper.ThickCurvesFromCurves(points.Select(center =>
            {
                Ellipse circle = Ellipse.Construct();
                circle.SetCirclePlaneCenterRadius(new Plane(center, plane.DirectionX, plane.DirectionY), center, 8 * vw.Projection.DeviceToWorldFactor);
                return (ICurve)circle;
            }));
        }

        /// <summary>The index of the curve, which is closest to the point</summary>
        public static int ClosestCurve(ParametricPath parametricPath, GeoPoint point)
        {
            return parametricPath.GetClosestCurve(point);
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
