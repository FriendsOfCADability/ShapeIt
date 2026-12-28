using CADability.GeoObject;
using CADability;
using System;
using System.Collections.Generic;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MathNet.Numerics.LinearAlgebra.Factorization;

namespace ShapeIt
{
    /// <summary>
    /// Describes how the measured connection of a <see cref="DistanceResult"/> may be shifted without changing its length
    /// and its direction. Used e.g. for centering: with <see cref="Plane"/> the connection may be moved to pass through
    /// any point, with <see cref="Line"/> only along <see cref="DistanceResult.FreedomDirection"/>.
    /// </summary>
    public enum DistanceFreedom
    {
        /// <summary>The connection is fixed (e.g. two skew lines, a point and a plane).</summary>
        None,
        /// <summary>The connection may be shifted along <see cref="DistanceResult.FreedomDirection"/> (e.g. two parallel lines, a line parallel to a plane).</summary>
        Line,
        /// <summary>The connection may be shifted freely in the plane perpendicular to it (e.g. two parallel planes, or any measurement along a fixed direction).</summary>
        Plane
    }

    /// <summary>
    /// Result of <see cref="DistanceCalculator.Calculate"/>: the connection between the two measured objects.
    /// <see cref="StartPoint"/> belongs to the first object, <see cref="EndPoint"/> to the second object.
    /// </summary>
    public class DistanceResult
    {
        /// <summary>Start point of the connection, on (or at the level of) the first object.</summary>
        public GeoPoint StartPoint { get; internal set; } = GeoPoint.Invalid;
        /// <summary>End point of the connection, on (or at the level of) the second object.</summary>
        public GeoPoint EndPoint { get; internal set; } = GeoPoint.Invalid;
        /// <summary>
        /// Normalized direction from <see cref="StartPoint"/> to <see cref="EndPoint"/>. When the two objects touch (length 0),
        /// this is the common normal of the objects, if the case defines one (e.g. the plane normal), otherwise invalid.
        /// In this case the sign is only meaningful where the geometry defines a side (e.g. from a line towards the axis of a cylinder).
        /// </summary>
        public GeoVector Direction { get; internal set; } = GeoVector.Invalid;
        /// <summary>How the connection may be shifted without changing the distance.</summary>
        public DistanceFreedom Freedom { get; internal set; } = DistanceFreedom.None;
        /// <summary>The normalized direction of the freedom, only valid for <see cref="DistanceFreedom.Line"/>.</summary>
        public GeoVector FreedomDirection { get; internal set; } = GeoVector.Invalid;
        /// <summary>
        /// The point on the first object which was actually used for the measurement. Differs from <see cref="StartPoint"/>
        /// when measuring along a fixed direction: then <see cref="StartPoint"/> is moved onto the dimension line.
        /// </summary>
        public GeoPoint DimStartPoint { get; internal set; } = GeoPoint.Invalid;
        /// <summary>The point on the second object which was actually used for the measurement, see <see cref="DimStartPoint"/>.</summary>
        public GeoPoint DimEndPoint { get; internal set; } = GeoPoint.Invalid;

        /// <summary>True, if a connection could be calculated.</summary>
        public bool IsValid => StartPoint.IsValid && EndPoint.IsValid;
        /// <summary>The distance, NaN if not valid.</summary>
        public double Length => IsValid ? StartPoint | EndPoint : double.NaN;

        /// <summary>A result with no valid connection.</summary>
        public static DistanceResult Invalid => new DistanceResult();

        internal DistanceResult Reversed()
        {
            return new DistanceResult
            {
                StartPoint = EndPoint,
                EndPoint = StartPoint,
                Direction = Direction.IsValid() ? -Direction : GeoVector.Invalid,
                Freedom = Freedom,
                FreedomDirection = FreedomDirection,
                DimStartPoint = DimEndPoint,
                DimEndPoint = DimStartPoint
            };
        }
    }

    /// <summary>
    /// Calculates the distance between two objects (vertices, edges, curves, faces or points) for dimensioning and positioning.
    /// Axes are not derived from faces: to measure from an axis, pass it as a <see cref="Line"/>.
    /// </summary>
    public static class DistanceCalculator
    {
        private enum Kind { Point, Curve, Face, Unknown }

        /// <summary>
        /// Calculate the connection between <paramref name="fromHere"/> and <paramref name="toHere"/>. Each object may be a
        /// <see cref="Vertex"/> or <see cref="GeoPoint"/>, an <see cref="Edge"/> or <see cref="ICurve"/> (e.g. an axis as a <see cref="Line"/>)
        /// or a <see cref="Face"/>. Faces are treated as their unbounded surfaces, lines as infinite lines.
        /// <para>
        /// If <paramref name="preferredDirection"/> is valid and not the null vector, the distance is measured along this direction:
        /// each object provides a point at its extreme level in this direction (a planar face perpendicular to the direction,
        /// the extreme line of a cylinder, the extremum of an arc, ...) and the result is the difference of these levels,
        /// placed on a line through <paramref name="preferredPoint"/>. The freedom is then always <see cref="DistanceFreedom.Plane"/>.
        /// </para>
        /// <para>
        /// Otherwise the result is a connection which is perpendicular to both objects (a critical point of the distance), e.g.
        /// between two parallel planes, a line parallel to a plane, a plane and a cylinder with an axis parallel to the plane, two
        /// cylinders with parallel axes, two skew lines. If there are several such connections (e.g. the near and the far side of
        /// a cylinder), <paramref name="preferredPoint"/> (typically the point where the user touched an object) selects the one
        /// closest to it, without a preferred point the near side is used. Intersecting objects (non parallel planes, a line
        /// crossing a plane) have no defined distance and yield an invalid result.
        /// </para>
        /// </summary>
        /// <param name="fromHere">The first object, <see cref="DistanceResult.StartPoint"/> lies on it.</param>
        /// <param name="toHere">The second object, <see cref="DistanceResult.EndPoint"/> lies on it.</param>
        /// <param name="preferredDirection">Direction to measure along, or invalid/null vector for a perpendicular connection.</param>
        /// <param name="preferredPoint">Selects among several solutions and positions the connection where there is a freedom; may be invalid.</param>
        /// <returns>The connection, check <see cref="DistanceResult.IsValid"/>.</returns>
        public static DistanceResult Calculate(object fromHere, object toHere, GeoVector preferredDirection, GeoPoint preferredPoint)
        {
            object a = Normalize(fromHere, out Kind ka);
            object b = Normalize(toHere, out Kind kb);
            if (ka == Kind.Unknown || kb == Kind.Unknown) return DistanceResult.Invalid;
            // order according to Point -> Curve -> Face to reduce the number of cases
            bool swapped = false;
            if (ka > kb)
            {
                (a, b) = (b, a);
                (ka, kb) = (kb, ka);
                swapped = true;
            }
            DistanceResult res;
            if (preferredDirection.IsValid() && !preferredDirection.IsNullVector())
            {
                res = AlongDirection(a, ka, b, kb, preferredDirection.Normalized, preferredPoint);
            }
            else
            {
                res = Perpendicular(a, ka, b, kb, preferredPoint, preferredPoint);
            }
            if (swapped) return res.Reversed();
            return res;
        }

        /// <summary>
        /// Calculate the perpendicular connection between two objects, which have both been touched by the user. In contrast to
        /// <see cref="Calculate(object, object, GeoVector, GeoPoint)"/> each object has its own touching point, which selects the
        /// side of this object, e.g. the near side of one cylinder and the far side of another cylinder.
        /// <para>
        /// When the objects touch each other (length 0) and one of them is a face, <see cref="DistanceResult.Direction"/> points
        /// away from the material: moving the second object in this direction (or the first one in the opposite direction)
        /// separates the objects.
        /// </para>
        /// </summary>
        /// <param name="fromHere">The first object, <see cref="DistanceResult.StartPoint"/> lies on it.</param>
        /// <param name="fromTouchingPoint">Where the first object was touched, may be invalid.</param>
        /// <param name="toHere">The second object, <see cref="DistanceResult.EndPoint"/> lies on it.</param>
        /// <param name="toTouchingPoint">Where the second object was touched, may be invalid.</param>
        /// <returns>The connection, check <see cref="DistanceResult.IsValid"/>.</returns>
        public static DistanceResult CalculateTouched(object fromHere, GeoPoint fromTouchingPoint, object toHere, GeoPoint toTouchingPoint)
        {
            object a = Normalize(fromHere, out Kind ka);
            object b = Normalize(toHere, out Kind kb);
            if (ka == Kind.Unknown || kb == Kind.Unknown) return DistanceResult.Invalid;
            DistanceResult res = ka > kb ? Perpendicular(b, kb, a, ka, toTouchingPoint, fromTouchingPoint).Reversed()
                : Perpendicular(a, ka, b, kb, fromTouchingPoint, toTouchingPoint);
            if (res.IsValid && res.Length <= Precision.eps && res.Direction.IsValid())
            {
                double away = 0.0; // positive, if the direction points away from the material
                if (a is Face fromFace) away = res.Direction * NormalAt(fromFace.Surface, res.StartPoint);
                else if (b is Face toFace) away = -(res.Direction * NormalAt(toFace.Surface, res.EndPoint));
                if (away < 0) res.Direction = -res.Direction;
            }
            return res;
        }

        private static object Normalize(object o, out Kind kind)
        {
            switch (o)
            {
                case GeoPoint p:
                    kind = p.IsValid ? Kind.Point : Kind.Unknown;
                    return p;
                case Vertex vtx:
                    kind = Kind.Point;
                    return vtx.Position;
                case Edge edge:
                    kind = edge.Curve3D != null ? Kind.Curve : Kind.Unknown;
                    return edge.Curve3D;
                case ICurve curve:
                    kind = Kind.Curve;
                    return curve;
                case Face face:
                    kind = Kind.Face;
                    return face;
                default:
                    kind = Kind.Unknown;
                    return o;
            }
        }

        /// <summary>
        /// Build a result from the two points. <paramref name="directionIfTouching"/> is used as <see cref="DistanceResult.Direction"/>
        /// when the two points coincide.
        /// </summary>
        private static DistanceResult Make(GeoPoint startPoint, GeoPoint endPoint, GeoVector directionIfTouching,
            DistanceFreedom freedom = DistanceFreedom.None, GeoVector freedomDirection = default)
        {
            DistanceResult res = new DistanceResult
            {
                StartPoint = startPoint,
                EndPoint = endPoint,
                DimStartPoint = startPoint,
                DimEndPoint = endPoint,
                Freedom = freedom
            };
            if (freedom == DistanceFreedom.Line && freedomDirection.IsValid() && !freedomDirection.IsNullVector())
                res.FreedomDirection = freedomDirection.Normalized;
            else if (freedom == DistanceFreedom.Line)
                res.Freedom = DistanceFreedom.None;
            GeoVector d = endPoint - startPoint;
            if (d.Length > Precision.eps) res.Direction = d.Normalized;
            else if (directionIfTouching.IsValid() && !directionIfTouching.IsNullVector()) res.Direction = directionIfTouching.Normalized;
            return res;
        }

        private static GeoPoint Closest(GeoPoint toHere, IEnumerable<GeoPoint> candidates)
        {
            GeoPoint res = GeoPoint.Invalid;
            double minDist = double.MaxValue;
            foreach (GeoPoint p in candidates)
            {
                double d = p | toHere;
                if (d < minDist)
                {
                    minDist = d;
                    res = p;
                }
            }
            return res;
        }

        /// <summary>
        /// Some point on the face, used when no preferred point is given.
        /// </summary>
        private static GeoPoint SomePointOnFace(Face face)
        {
            return face.Surface.PointAt(face.Domain.GetCenter());
        }

        private static GeoVector SomePerpendicular(GeoVector v)
        {
            GeoVector n = v ^ GeoVector.XAxis;
            if (n.Length < 0.5 * v.Length) n = v ^ GeoVector.YAxis;
            return n.Normalized;
        }

        private static GeoVector NormalAt(ISurface surface, GeoPoint p)
        {
            return surface.GetNormal(surface.PositionOf(p));
        }

        /// <summary>
        /// Two round objects (cylinder or sphere, radius 0 for a point on an axis) with centers <paramref name="c1"/> and <paramref name="c2"/>
        /// on a common normal <paramref name="u"/> (from c1 to c2). Returns the points on both objects: the ones closest to
        /// <paramref name="near1"/> resp. <paramref name="near2"/> or, without such a point, the side facing the other object.
        /// </summary>
        private static (GeoPoint, GeoPoint) RadialPair(GeoPoint c1, double r1, GeoPoint c2, double r2, GeoVector u, GeoPoint near1, GeoPoint near2)
        {
            GeoVector n = u.Normalized;
            return (near1.IsValid ? Closest(near1, new GeoPoint[] { c1 + r1 * n, c1 - r1 * n }) : c1 + r1 * n,
                near2.IsValid ? Closest(near2, new GeoPoint[] { c2 + r2 * n, c2 - r2 * n }) : c2 - r2 * n);
        }

        /// <summary>
        /// The point which positions the connection where there is a freedom: in the middle of the two touching points
        /// or the only valid one of them.
        /// </summary>
        private static GeoPoint Middle(GeoPoint near1, GeoPoint near2)
        {
            if (near1.IsValid && near2.IsValid) return new GeoPoint(near1, near2);
            return near1.IsValid ? near1 : near2;
        }

        /// <summary>
        /// The direction from <paramref name="center"/> to the touching point <paramref name="near"/>, perpendicular to <paramref name="axis"/>
        /// (null vector: any direction). Used when all directions are perpendicular connections, e.g. from a point on the axis of a cylinder.
        /// Returns the null vector, if there is no such direction.
        /// </summary>
        private static GeoVector RadialTo(GeoPoint near, GeoPoint center, GeoVector axis)
        {
            if (!near.IsValid) return GeoVector.NullVector;
            GeoVector res = near - center;
            if (!axis.IsNullVector()) res = res - (res * axis.Normalized) * axis.Normalized;
            return res.Length < Precision.eps ? GeoVector.NullVector : res.Normalized;
        }

        #region measuring along a fixed direction
        private static DistanceResult AlongDirection(object a, Kind ka, object b, Kind kb, GeoVector dir, GeoPoint preferredPoint)
        {
            GeoPoint p1 = LevelPoint(a, ka, dir, preferredPoint);
            if (!p1.IsValid) return DistanceResult.Invalid;
            GeoPoint p2 = LevelPoint(b, kb, dir, preferredPoint.IsValid ? preferredPoint : p1);
            if (!p2.IsValid) return DistanceResult.Invalid;
            // the dimension line goes through the preferred point (or between the two points) in the direction dir
            GeoPoint m = preferredPoint.IsValid ? preferredPoint : new GeoPoint(p1, p2);
            GeoPoint startPoint = Geometry.DropPL(p1, m, dir);
            GeoPoint endPoint = Geometry.DropPL(p2, m, dir);
            DistanceResult res = Make(startPoint, endPoint, dir, DistanceFreedom.Plane);
            res.DimStartPoint = p1;
            res.DimEndPoint = p2;
            return res;
        }

        /// <summary>
        /// A point of the object at its extreme level in direction <paramref name="dir"/>. <paramref name="near"/> selects
        /// among several candidates and positions the point where the level is the same along a line or plane.
        /// </summary>
        private static GeoPoint LevelPoint(object o, Kind kind, GeoVector dir, GeoPoint near)
        {
            switch (kind)
            {
                case Kind.Point:
                    return (GeoPoint)o;
                case Kind.Curve:
                    {
                        ICurve curve = (ICurve)o;
                        if (curve is Line line)
                        {
                            if (Precision.IsPerpendicular(line.StartDirection, dir, false))
                            {   // the whole line is at the same level
                                if (near.IsValid) return Geometry.DropPL(near, line.StartPoint, line.StartDirection);
                                return line.PointAt(0.5);
                            }
                            // otherwise the endpoints are the extremes, see below
                        }
                        else if (curve.GetPlanarState() == PlanarState.Planar && Precision.SameDirection(curve.GetPlane().Normal, dir, false))
                        {   // the whole curve is at the same level
                            if (near.IsValid) return curve.PointAt(curve.PositionOf(near));
                            return curve.StartPoint;
                        }
                        List<GeoPoint> candidates = new List<GeoPoint>();
                        double[] extrema = curve.GetExtrema(dir);
                        if (extrema != null)
                        {
                            foreach (double t in extrema)
                            {
                                if (t >= -1e-6 && t <= 1 + 1e-6) candidates.Add(curve.PointAt(t));
                            }
                        }
                        if (!curve.IsClosed)
                        {
                            candidates.Add(curve.StartPoint);
                            candidates.Add(curve.EndPoint);
                        }
                        if (candidates.Count == 0) return GeoPoint.Invalid;
                        if (near.IsValid) return Closest(near, candidates);
                        return candidates[0];
                    }
                case Kind.Face:
                    {
                        Face face = (Face)o;
                        GeoPoint nearOnFace = near.IsValid ? near : SomePointOnFace(face);
                        if (face.Surface is PlaneSurface ps)
                        {
                            if (Precision.SameDirection(ps.Normal, dir, false)) return ps.Plane.FootPoint(nearOnFace);
                            return GeoPoint.Invalid; // an inclined plane has no extreme level
                        }
                        if (face.Surface is ICylinder cyl)
                        {
                            Axis axis = cyl.Axis;
                            if (!Precision.IsPerpendicular(axis.Direction, dir, false)) return GeoPoint.Invalid;
                            GeoPoint c = Geometry.DropPL(nearOnFace, axis.Location, axis.Direction);
                            return Closest(nearOnFace, new GeoPoint[] { c + cyl.Radius * dir, c - cyl.Radius * dir });
                        }
                        if (face.Surface is ISphere sphere)
                        {
                            return Closest(nearOnFace, new GeoPoint[] { sphere.Center + sphere.Radius * dir, sphere.Center - sphere.Radius * dir });
                        }
                        return GeoPoint.Invalid;
                    }
            }
            return GeoPoint.Invalid;
        }
        #endregion

        #region perpendicular connection
        private static DistanceResult Perpendicular(object a, Kind ka, object b, Kind kb, GeoPoint near1, GeoPoint near2)
        {
            switch (ka)
            {
                case Kind.Point:
                    switch (kb)
                    {
                        case Kind.Point: return Make((GeoPoint)a, (GeoPoint)b, GeoVector.Invalid);
                        case Kind.Curve: return PointCurve((GeoPoint)a, (ICurve)b, near2);
                        case Kind.Face: return PointFace((GeoPoint)a, (Face)b, near2);
                    }
                    break;
                case Kind.Curve:
                    switch (kb)
                    {
                        case Kind.Curve: return CurveCurve((ICurve)a, (ICurve)b, near1, near2);
                        case Kind.Face: return CurveFace((ICurve)a, (Face)b, near1, near2);
                    }
                    break;
                case Kind.Face:
                    return FaceFace((Face)a, (Face)b, near1, near2);
            }
            return DistanceResult.Invalid;
        }

        private static DistanceResult PointCurve(GeoPoint p, ICurve curve, GeoPoint near)
        {
            if (curve is Line line)
            {
                return Make(p, Geometry.DropPL(p, line.StartPoint, line.StartDirection), GeoVector.Invalid);
            }
            if (curve is Ellipse elli && elli.IsCircle)
            {
                GeoVector u = elli.Plane.FootPoint(p) - elli.Center;
                if (u.Length < Precision.eps) u = RadialTo(near, elli.Center, elli.Plane.Normal); // on the axis: all points of the circle have the same distance
                if (u.IsNullVector()) return DistanceResult.Invalid;
                u.Norm();
                GeoPoint onCircle = elli.Center + elli.Radius * u;
                if (near.IsValid) onCircle = Closest(near, new GeoPoint[] { onCircle, elli.Center - elli.Radius * u });
                return Make(p, onCircle, u);
            }
            if (near.IsValid)
            {
                DistanceResult res = Numeric(new Side(p), new Side(curve), GeoPoint.Invalid, near);
                if (res.IsValid) return res;
            }
            return Make(p, curve.PointAt(curve.PositionOf(p)), GeoVector.Invalid);
        }

        private static DistanceResult PointFace(GeoPoint p, Face face, GeoPoint near)
        {
            ISurface surface = face.Surface;
            if (surface is PlaneSurface ps)
            {
                return Make(p, ps.Plane.FootPoint(p), ps.Normal);
            }
            GeoPoint[] candidates;
            if (surface is ICylinder cyl)
            {
                Axis axis = cyl.Axis;
                GeoPoint c = Geometry.DropPL(p, axis.Location, axis.Direction);
                GeoVector u = p - c;
                if (u.Length < Precision.eps) u = RadialTo(near, c, axis.Direction); // on the axis
                if (u.IsNullVector()) return DistanceResult.Invalid;
                u.Norm();
                candidates = new GeoPoint[] { c + cyl.Radius * u, c - cyl.Radius * u };
            }
            else if (surface is ISphere sphere)
            {
                GeoVector u = p - sphere.Center;
                if (u.Length < Precision.eps) u = RadialTo(near, sphere.Center, GeoVector.NullVector); // in the center
                if (u.IsNullVector()) return DistanceResult.Invalid;
                u.Norm();
                candidates = new GeoPoint[] { sphere.Center + sphere.Radius * u, sphere.Center - sphere.Radius * u };
            }
            else
            {
                candidates = surface.PerpendicularFoot(p).Select(uv => surface.PointAt(uv)).ToArray();
            }
            if (candidates.Length == 0) return Numeric(new Side(p), new Side(face), GeoPoint.Invalid, near);
            GeoPoint onFace = Closest(near.IsValid ? near : p, candidates);
            return Make(p, onFace, NormalAt(surface, onFace));
        }

        private static DistanceResult CurveCurve(ICurve c1, ICurve c2, GeoPoint near1, GeoPoint near2)
        {
            if (c1 is Line l1 && c2 is Line l2)
            {
                if (Precision.SameDirection(l1.StartDirection, l2.StartDirection, false))
                {   // two parallel lines: the connection may slide along the lines
                    GeoVector d = Geometry.DropPL(l2.StartPoint, l1.StartPoint, l1.StartDirection) - l2.StartPoint;
                    if (d.Length < Precision.eps) return DistanceResult.Invalid; // identical lines
                    GeoPoint m = Middle(near1, near2);
                    if (!m.IsValid) m = new GeoPoint(l1.PointAt(0.5), l2.PointAt(0.5));
                    // both foot points of m lie in the plane through m perpendicular to the lines
                    return Make(Geometry.DropPL(m, l1.StartPoint, l1.StartDirection), Geometry.DropPL(m, l2.StartPoint, l2.StartDirection),
                        GeoVector.Invalid, DistanceFreedom.Line, l1.StartDirection);
                }
                double dist = Geometry.DistLL(l1.StartPoint, l1.StartDirection, l2.StartPoint, l2.StartDirection, out double par1, out double par2);
                if (par1 == double.MaxValue || dist < Precision.eps) return DistanceResult.Invalid; // intersecting lines
                return Make(l1.StartPoint + par1 * l1.StartDirection, l2.StartPoint + par2 * l2.StartDirection, GeoVector.Invalid);
            }
            {   // a line parallel to the axis of a circle, e.g. an axis and a circular edge
                Line line = c1 as Line ?? c2 as Line;
                Ellipse circle = (c1 as Ellipse) ?? (c2 as Ellipse);
                if (line != null && circle != null && circle.IsCircle && Precision.SameDirection(line.StartDirection, circle.Plane.Normal, false))
                {
                    GeoPoint onLine = circle.Plane.FootPoint(line.StartPoint); // where the line pierces the plane of the circle
                    GeoVector u = onLine - circle.Center;
                    if (u.Length < Precision.eps) return DistanceResult.Invalid; // the line is the axis of the circle
                    GeoPoint onCircle, nearCircle = c1 == line ? near2 : near1;
                    if (nearCircle.IsValid) onCircle = Closest(nearCircle, new GeoPoint[] { circle.Center + circle.Radius * u.Normalized, circle.Center - circle.Radius * u.Normalized });
                    else onCircle = circle.Center + circle.Radius * u.Normalized;
                    if (c1 == line) return Make(onLine, onCircle, GeoVector.Invalid);
                    else return Make(onCircle, onLine, GeoVector.Invalid);
                }
            }
            return Numeric(new Side(c1), new Side(c2), near1, near2);
        }

        private static DistanceResult CurveFace(ICurve curve, Face face, GeoPoint near1, GeoPoint near2)
        {
            ISurface surface = face.Surface;
            if (curve is Line line)
            {
                GeoVector ld = line.StartDirection;
                GeoPoint m = Middle(near1, near2);
                GeoPoint onLine = m.IsValid ? Geometry.DropPL(m, line.StartPoint, ld) : line.PointAt(0.5);
                if (surface is PlaneSurface ps)
                {
                    if (!Precision.IsPerpendicular(ps.Normal, ld, false)) return DistanceResult.Invalid; // the line crosses the plane
                    return Make(onLine, ps.Plane.FootPoint(onLine), ps.Normal, DistanceFreedom.Line, ld);
                }
                if (surface is ICylinder cyl)
                {
                    Axis axis = cyl.Axis;
                    if (Precision.SameDirection(axis.Direction, ld, false))
                    {   // line parallel to the axis of the cylinder (e.g. the axis of a hole and the cylindrical face of another hole)
                        GeoPoint c = Geometry.DropPL(onLine, axis.Location, axis.Direction);
                        GeoVector u = c - onLine;
                        if (u.Length < Precision.eps) u = RadialTo(near2, c, axis.Direction); // the line is the axis of the cylinder
                        if (u.IsNullVector()) return DistanceResult.Invalid;
                        (GeoPoint _, GeoPoint onCyl) = RadialPair(onLine, 0.0, c, cyl.Radius, u, near1, near2);
                        return Make(onLine, onCyl, u, DistanceFreedom.Line, ld);
                    }
                    else
                    {
                        Geometry.DistLL(line.StartPoint, ld, axis.Location, axis.Direction, out double par1, out double par2);
                        if (par1 == double.MaxValue) return DistanceResult.Invalid;
                        GeoPoint q = line.StartPoint + par1 * ld;
                        GeoPoint c = axis.Location + par2 * axis.Direction;
                        GeoVector u = c - q;
                        if (u.Length < Precision.eps) return DistanceResult.Invalid; // the line crosses the axis
                        (GeoPoint _, GeoPoint onCyl) = RadialPair(q, 0.0, c, cyl.Radius, u, near1, near2);
                        return Make(q, onCyl, u);
                    }
                }
                if (surface is ISphere sphere)
                {
                    GeoPoint q = Geometry.DropPL(sphere.Center, line.StartPoint, ld);
                    GeoVector u = sphere.Center - q;
                    if (u.Length < Precision.eps) return DistanceResult.Invalid; // the line passes through the center
                    (GeoPoint _, GeoPoint onSphere) = RadialPair(q, 0.0, sphere.Center, sphere.Radius, u, near1, near2);
                    return Make(q, onSphere, u);
                }
                return Numeric(new Side(curve), new Side(face), near1, near2);
            }
            if (surface is PlaneSurface pls)
            {
                GeoVector n = pls.Normal;
                GeoPoint onCurve;
                if (curve.GetPlanarState() == PlanarState.Planar && Precision.SameDirection(curve.GetPlane().Normal, n, false))
                {   // a planar curve parallel to the plane: all points have the same distance
                    onCurve = near1.IsValid ? curve.PointAt(curve.PositionOf(near1)) : curve.StartPoint;
                }
                else
                {
                    List<GeoPoint> candidates = new List<GeoPoint>();
                    if (curve is Ellipse elli && elli.IsCircle)
                    {   // the extrema of the full circle, even if they are outside of an arc
                        GeoVector v = n - (n * elli.Plane.Normal.Normalized) * elli.Plane.Normal.Normalized;
                        if (v.Length > Precision.eps)
                        {
                            v.Norm();
                            candidates.Add(elli.Center + elli.Radius * v);
                            candidates.Add(elli.Center - elli.Radius * v);
                        }
                    }
                    else
                    {
                        double[] extrema = curve.GetExtrema(n);
                        if (extrema != null)
                        {
                            foreach (double t in extrema)
                            {
                                if (t >= -1e-6 && t <= 1 + 1e-6) candidates.Add(curve.PointAt(t));
                            }
                        }
                    }
                    if (candidates.Count == 0) return DistanceResult.Invalid;
                    if (near1.IsValid) onCurve = Closest(near1, candidates);
                    else onCurve = candidates.OrderBy(p => Math.Abs(pls.Plane.Distance(p))).First();
                }
                return Make(onCurve, pls.Plane.FootPoint(onCurve), n);
            }
            return Numeric(new Side(curve), new Side(face), near1, near2);
        }

        private static int SurfaceRank(ISurface surface)
        {
            if (surface is PlaneSurface) return 0;
            if (surface is ICylinder) return 1;
            if (surface is ISphere) return 2;
            return 3;
        }

        private static DistanceResult FaceFace(Face f1, Face f2, GeoPoint near1, GeoPoint near2)
        {
            if (SurfaceRank(f1.Surface) > SurfaceRank(f2.Surface)) return FaceFace(f2, f1, near2, near1).Reversed();
            GeoPoint middle = Middle(near1, near2);
            ISurface s1 = f1.Surface;
            ISurface s2 = f2.Surface;
            if (s1 is PlaneSurface ps1)
            {
                Plane pln = ps1.Plane;
                GeoVector n = ps1.Normal;
                if (s2 is PlaneSurface ps2)
                {
                    if (!Precision.SameDirection(n, ps2.Normal, false)) return DistanceResult.Invalid; // intersecting planes
                    GeoPoint sp = pln.FootPoint(middle.IsValid ? middle : SomePointOnFace(f1));
                    return Make(sp, ps2.Plane.FootPoint(sp), n, DistanceFreedom.Plane);
                }
                if (s2 is ICylinder cyl)
                {
                    Axis axis = cyl.Axis;
                    if (!Precision.IsPerpendicular(n, axis.Direction, false)) return DistanceResult.Invalid;
                    GeoPoint c = Geometry.DropPL(middle.IsValid ? middle : SomePointOnFace(f2), axis.Location, axis.Direction);
                    GeoPoint onPlane = pln.FootPoint(c);
                    GeoVector u = c - onPlane;
                    if (u.Length < Precision.eps) u = n; // the axis lies in the plane
                    (GeoPoint _, GeoPoint onCyl) = RadialPair(onPlane, 0.0, c, cyl.Radius, u, near1, near2);
                    return Make(onPlane, onCyl, u, DistanceFreedom.Line, axis.Direction);
                }
                if (s2 is ISphere sphere)
                {
                    GeoPoint onPlane = pln.FootPoint(sphere.Center);
                    GeoVector u = sphere.Center - onPlane;
                    if (u.Length < Precision.eps) u = n;
                    (GeoPoint _, GeoPoint onSphere) = RadialPair(onPlane, 0.0, sphere.Center, sphere.Radius, u, near1, near2);
                    return Make(onPlane, onSphere, u);
                }
            }
            else if (s1 is ICylinder cyl1)
            {
                Axis ax1 = cyl1.Axis;
                if (s2 is ICylinder cyl2)
                {
                    Axis ax2 = cyl2.Axis;
                    if (Precision.SameDirection(ax1.Direction, ax2.Direction, false))
                    {
                        GeoPoint c1 = Geometry.DropPL(middle.IsValid ? middle : SomePointOnFace(f1), ax1.Location, ax1.Direction);
                        GeoPoint c2 = Geometry.DropPL(c1, ax2.Location, ax2.Direction);
                        GeoVector u = c2 - c1;
                        if (u.Length < Precision.eps)
                        {   // coaxial cylinders: the wall thickness or, for the same radius, the diameter
                            GeoVector radial = GeoVector.NullVector;
                            if (near1.IsValid) radial = RadialTo(near1, c1, ax1.Direction);
                            if (radial.IsNullVector()) radial = RadialTo(near2, c1, ax1.Direction);
                            if (radial.IsNullVector()) radial = SomePerpendicular(ax1.Direction);
                            if (Math.Abs(cyl1.Radius - cyl2.Radius) < Precision.eps)
                                return Make(c1 - cyl1.Radius * radial, c1 + cyl1.Radius * radial, radial);
                            double side = near2.IsValid && (near2 - c1) * radial < 0 ? -1.0 : 1.0; // the opposite side was touched
                            return Make(c1 + cyl1.Radius * radial, c1 + side * cyl2.Radius * radial, radial);
                        }
                        (GeoPoint sp, GeoPoint ep) = RadialPair(c1, cyl1.Radius, c2, cyl2.Radius, u, near1, near2);
                        return Make(sp, ep, u, DistanceFreedom.Line, ax1.Direction);
                    }
                    else
                    {
                        Geometry.DistLL(ax1.Location, ax1.Direction, ax2.Location, ax2.Direction, out double par1, out double par2);
                        if (par1 == double.MaxValue) return DistanceResult.Invalid;
                        GeoPoint c1 = ax1.Location + par1 * ax1.Direction;
                        GeoPoint c2 = ax2.Location + par2 * ax2.Direction;
                        GeoVector u = c2 - c1;
                        if (u.Length < Precision.eps) return DistanceResult.Invalid; // intersecting axes
                        (GeoPoint sp, GeoPoint ep) = RadialPair(c1, cyl1.Radius, c2, cyl2.Radius, u, near1, near2);
                        return Make(sp, ep, u);
                    }
                }
                if (s2 is ISphere sphere)
                {
                    GeoPoint c1 = Geometry.DropPL(sphere.Center, ax1.Location, ax1.Direction);
                    GeoVector u = sphere.Center - c1;
                    if (u.Length < Precision.eps) return DistanceResult.Invalid; // center on the axis
                    (GeoPoint sp, GeoPoint ep) = RadialPair(c1, cyl1.Radius, sphere.Center, sphere.Radius, u, near1, near2);
                    return Make(sp, ep, u);
                }
            }
            else if (s1 is ISphere sph1 && s2 is ISphere sph2)
            {
                GeoVector u = sph2.Center - sph1.Center;
                if (u.Length < Precision.eps)
                {   // concentric spheres
                    GeoVector radial = RadialTo(near1, sph1.Center, GeoVector.NullVector);
                    if (radial.IsNullVector()) radial = RadialTo(near2, sph1.Center, GeoVector.NullVector);
                    if (radial.IsNullVector()) radial = GeoVector.XAxis;
                    double side = near2.IsValid && (near2 - sph1.Center) * radial < 0 ? -1.0 : 1.0; // the opposite side was touched
                    return Make(sph1.Center + sph1.Radius * radial, sph1.Center + side * sph2.Radius * radial, radial);
                }
                (GeoPoint sp, GeoPoint ep) = RadialPair(sph1.Center, sph1.Radius, sph2.Center, sph2.Radius, u, near1, near2);
                return Make(sp, ep, u);
            }
            // general surfaces: first close to the touching points, then a numerical search within the domains of the faces
            DistanceResult numeric = Numeric(new Side(f1), new Side(f2), near1, near2);
            if (numeric.IsValid) return numeric;
            GeoPoint2D uv1 = near1.IsValid ? s1.PositionOf(near1) : f1.Domain.GetCenter();
            GeoPoint2D uv2 = near2.IsValid ? s2.PositionOf(near2) : f2.Domain.GetCenter();
            if (!f1.Domain.ContainsEps(uv1, Precision.eps)) uv1 = f1.Domain.GetCenter();
            if (!f2.Domain.ContainsEps(uv2, Precision.eps)) uv2 = f2.Domain.GetCenter();
            try
            {
                if (Surfaces.PerpendicularConnection(s1, f1.Domain, s2, f2.Domain, ref uv1, ref uv2))
                {
                    GeoPoint sp = s1.PointAt(uv1);
                    return Make(sp, s2.PointAt(uv2), NormalAt(s1, sp));
                }
            }
            catch (NotImplementedException) { } // e.g. surfaces without second derivatives
            return DistanceResult.Invalid;
        }
        #endregion

        #region numerical solution
        /// <summary>
        /// One of the two objects for <see cref="Numeric"/>: a point (no parameter), a curve (one parameter) or a surface (two parameters).
        /// </summary>
        private class Side
        {
            private readonly GeoPoint point;
            private readonly ICurve curve;
            private readonly Face face;
            private readonly double[] maxStep; // limits the step of the iteration, so that it doesn't jump to the opposite side
            private readonly double[] min, max; // the valid range of the parameters
            private readonly double[] period; // 0.0: not periodic

            public Side(GeoPoint point)
            {
                this.point = point;
                maxStep = min = max = period = new double[0];
            }

            public Side(ICurve curve)
            {
                this.curve = curve;
                bool unbounded = curve is Line || curve is Ellipse; // arcs are treated as full circles
                period = new double[] { curve.IsClosed ? 1.0 : 0.0 };
                min = new double[] { unbounded || curve.IsClosed ? double.MinValue : 0.0 };
                max = new double[] { unbounded || curve.IsClosed ? double.MaxValue : 1.0 };
                maxStep = new double[] { curve is Line ? double.MaxValue : curve is Ellipse e ? 0.2 * Math.PI / Math.Abs(e.SweepParameter) : 0.1 };
            }

            public Side(Face face)
            {
                this.face = face;
                ISurface surface = face.Surface;
                BoundingRect domain = face.Domain;
                // surfaces which are defined beyond the bounds of the face
                bool unbounded = surface is PlaneSurface || surface is ICylinder || surface is ISphere || surface is ConicalSurface || surface is ToroidalSurface;
                period = new double[] { surface.IsUPeriodic ? surface.UPeriod : 0.0, surface.IsVPeriodic ? surface.VPeriod : 0.0 };
                double[] low = { domain.Left, domain.Bottom }, high = { domain.Right, domain.Top };
                min = new double[2];
                max = new double[2];
                maxStep = new double[2];
                for (int i = 0; i < 2; i++)
                {
                    bool free = unbounded || period[i] > 0;
                    min[i] = free ? double.MinValue : low[i];
                    max[i] = free ? double.MaxValue : high[i];
                    maxStep[i] = surface is PlaneSurface ? double.MaxValue : period[i] > 0 ? 0.1 * period[i] : 0.25 * (high[i] - low[i]);
                }
            }

            public int Count => period.Length;

            /// <summary>The parameters of the point on this object close to <paramref name="p"/>, or somewhere in the middle if invalid.</summary>
            public double[] Start(GeoPoint p)
            {
                double[] res;
                if (curve != null)
                {
                    res = new double[] { p.IsValid ? curve.PositionOf(p) : 0.5 };
                }
                else if (face != null)
                {
                    GeoPoint2D uv = p.IsValid ? face.Surface.PositionOf(p) : face.Domain.GetCenter();
                    res = new double[] { uv.x, uv.y };
                }
                else return new double[0];
                for (int i = 0; i < res.Length; i++)
                {
                    if (double.IsNaN(res[i]) || double.IsInfinity(res[i])) return Start(GeoPoint.Invalid);
                    res[i] = Math.Max(min[i], Math.Min(max[i], res[i]));
                }
                return res;
            }

            /// <summary>The factor for the step, which is necessary to respect the maximum step.</summary>
            public double StepFactor(double[] step)
            {
                double res = 1.0;
                for (int i = 0; i < Count; i++)
                {
                    if (Math.Abs(step[i]) * res > maxStep[i]) res = maxStep[i] / Math.Abs(step[i]);
                }
                return res;
            }

            public void Move(double[] parameters, double[] step, double factor)
            {
                for (int i = 0; i < Count; i++)
                {
                    parameters[i] = Math.Max(min[i], Math.Min(max[i], parameters[i] + factor * step[i]));
                    // a closed curve is only defined between 0 and 1
                    if (curve != null && period[i] > 0) parameters[i] -= Math.Floor(parameters[i]);
                }
            }

            /// <summary>The point and its first and second derivatives.</summary>
            public GeoPoint Evaluate(double[] parameters, out GeoVector[] deriv, out GeoVector[,] deriv2)
            {
                deriv = new GeoVector[Count];
                deriv2 = new GeoVector[Count, Count];
                if (curve != null)
                {
                    if (curve.TryPointDeriv2At(parameters[0], out GeoPoint location, out GeoVector d1, out GeoVector d2))
                    {
                        deriv[0] = d1;
                        deriv2[0, 0] = d2;
                        return location;
                    }
                    const double h = 1e-6;
                    deriv[0] = curve.DirectionAt(parameters[0]);
                    deriv2[0, 0] = (1.0 / (2 * h)) * (curve.DirectionAt(parameters[0] + h) - curve.DirectionAt(parameters[0] - h));
                    return curve.PointAt(parameters[0]);
                }
                if (face != null)
                {
                    face.Surface.Derivative2At(new GeoPoint2D(parameters[0], parameters[1]), out GeoPoint location, out GeoVector du, out GeoVector dv,
                        out GeoVector duu, out GeoVector dvv, out GeoVector duv);
                    deriv[0] = du;
                    deriv[1] = dv;
                    deriv2[0, 0] = duu;
                    deriv2[1, 1] = dvv;
                    deriv2[0, 1] = deriv2[1, 0] = duv;
                    return location;
                }
                return point;
            }
        }

        /// <summary>
        /// Numerical search for the connection which is perpendicular to both objects, starting at the touching points.
        /// </summary>
        private static DistanceResult Numeric(Side side1, Side side2, GeoPoint near1, GeoPoint near2)
        {
            try
            {
                double[] start1 = side1.Start(near1), start2 = side2.Start(near2);
                DistanceResult res = Newton(side1, side2, (double[])start1.Clone(), (double[])start2.Clone());
                if (res.IsValid) return res;
                // start at the touching point of one object and the closest point on the other object
                res = Newton(side1, side2, (double[])start1.Clone(), side2.Start(side1.Evaluate(start1, out _, out _)));
                if (res.IsValid) return res;
                return Newton(side1, side2, side1.Start(side2.Evaluate(start2, out _, out _)), (double[])start2.Clone());
            }
            catch (NotImplementedException) // e.g. surfaces without second derivatives
            {
                return DistanceResult.Invalid;
            }
        }

        /// <summary>
        /// Newton iteration for a critical point of the squared distance f = |p1 - p2|^2 / 2 of the two objects. The step is limited,
        /// because the critical point close to the start position is wanted, not just any of them. The system may be singular, e.g. for
        /// concentric circles, where there are infinitely many solutions. Then the smallest possible step is used.
        /// </summary>
        private static DistanceResult Newton(Side side1, Side side2, double[] par1, double[] par2)
        {
            int n1 = side1.Count, n = n1 + side2.Count;
            for (int iteration = 0; iteration < 200; iteration++)
            {
                GeoPoint p1 = side1.Evaluate(par1, out GeoVector[] d1, out GeoVector[,] dd1);
                GeoPoint p2 = side2.Evaluate(par2, out GeoVector[] d2, out GeoVector[,] dd2);
                GeoVector d = p1 - p2;
                double[] scale = new double[n]; // the step is calculated in units of length
                GeoVector[] tangent = new GeoVector[n]; // the normalized derivatives of d
                for (int i = 0; i < n; i++)
                {
                    GeoVector v = i < n1 ? d1[i] : -d2[i - n1];
                    if (v.Length < 1e-10) return DistanceResult.Invalid; // a pole or the apex of a cone
                    scale[i] = 1.0 / v.Length;
                    tangent[i] = scale[i] * v;
                }
                Vector<double> gradient = Vector<double>.Build.Dense(n, i => d * tangent[i]);
                Matrix<double> hessian = Matrix<double>.Build.Dense(n, n, (i, j) =>
                {
                    double h = tangent[i] * tangent[j];
                    if (i < n1 && j < n1) h += scale[i] * scale[j] * (d * dd1[i, j]);
                    else if (i >= n1 && j >= n1) h -= scale[i] * scale[j] * (d * dd2[i - n1, j - n1]);
                    return h;
                });
                if (hessian.Enumerate().Any(h => double.IsNaN(h) || double.IsInfinity(h))) return DistanceResult.Invalid;
                Evd<double> evd = hessian.Evd(Symmetricity.Symmetric);
                double maxEigenvalue = evd.D.Diagonal().AbsoluteMaximum();
                Vector<double> step = Vector<double>.Build.Dense(n);
                for (int i = 0; i < n; i++)
                {
                    double eigenvalue = evd.D[i, i];
                    if (Math.Abs(eigenvalue) < 1e-8 * maxEigenvalue) continue;
                    Vector<double> eigenvector = evd.EigenVectors.Column(i);
                    step -= (eigenvector * gradient / eigenvalue) * eigenvector;
                }
                double length = d.Length;
                if (step.L2Norm() < 1e-3 * Precision.eps && gradient.L2Norm() <= Math.Max(1e-6 * length, 1e-3 * Precision.eps))
                {
                    if (length > Precision.eps) return Make(p1, p2, GeoVector.Invalid);
                    // The objects have a common point. This is only a valid connection, when a face is touched tangentially.
                    if (side2.Count != 2) return DistanceResult.Invalid;
                    GeoVector normal = (tangent[n - 2] ^ tangent[n - 1]).Normalized;
                    for (int i = 0; i < n1; i++) if (Math.Abs(normal * tangent[i]) > 1e-6) return DistanceResult.Invalid;
                    return Make(p1, p2, normal);
                }
                double[] step1 = new double[n1], step2 = new double[n - n1];
                for (int i = 0; i < n; i++)
                {
                    if (i < n1) step1[i] = scale[i] * step[i];
                    else step2[i - n1] = scale[i] * step[i];
                }
                double factor = Math.Min(side1.StepFactor(step1), side2.StepFactor(step2));
                side1.Move(par1, step1, factor);
                side2.Move(par2, step2, factor);
            }
            return DistanceResult.Invalid;
        }
        #endregion

        internal static bool DistanceBetweenFaceAndEdge(Face face, GeoPoint faceTouchingPoint, Edge edge, GeoPoint edgeTouchingPoint, out GeoPoint2D onFace, out double onEdge)
        {
            onFace = GeoPoint2D.Invalid;
            onEdge = double.NaN;

            // TODO: replace by Calculate, when ParametricPositionAction is ported to the positioning action
            if (face.Surface is PlaneSurface ps)
            {   // distance to line or arc

            }
            else if (face.Surface is CylindricalSurface cyl)
            {
                if (edge.Curve3D is Line line)
                {
                    double dist = Geometry.DistLL(cyl.Location, cyl.Axis, line.StartPoint, line.StartDirection, out double par1, out double par2);
                    if (dist > cyl.RadiusX)
                    {   // we must be outside the cylinder, or are there valid other cases?
                        GeoPoint sp = cyl.Location + par1 * cyl.Axis;
                        GeoPoint ep = line.StartPoint + par2 * line.StartDirection;
                        GeoPoint2D[] ip2d = cyl.GetLineIntersection(ep, sp - ep);
                        onFace = ip2d.MinBy(p2d => cyl.PointAt(p2d) | faceTouchingPoint);
                        onEdge = par2;
                        return true;
                    }
                }
            }
            return false;
        }
    }
}
