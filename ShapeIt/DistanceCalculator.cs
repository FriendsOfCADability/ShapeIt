using CADability.GeoObject;
using CADability;
using System;
using System.Collections.Generic;
using System.Linq;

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
                res = Perpendicular(a, ka, b, kb, preferredPoint);
            }
            if (swapped) return res.Reversed();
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
        /// <paramref name="preferredPoint"/> or, without a preferred point, the sides facing each other.
        /// </summary>
        private static (GeoPoint, GeoPoint) RadialPair(GeoPoint c1, double r1, GeoPoint c2, double r2, GeoVector u, GeoPoint preferredPoint)
        {
            GeoVector n = u.Normalized;
            if (preferredPoint.IsValid)
            {
                return (Closest(preferredPoint, new GeoPoint[] { c1 + r1 * n, c1 - r1 * n }),
                    Closest(preferredPoint, new GeoPoint[] { c2 + r2 * n, c2 - r2 * n }));
            }
            return (c1 + r1 * n, c2 - r2 * n);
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
        private static DistanceResult Perpendicular(object a, Kind ka, object b, Kind kb, GeoPoint preferredPoint)
        {
            switch (ka)
            {
                case Kind.Point:
                    switch (kb)
                    {
                        case Kind.Point: return Make((GeoPoint)a, (GeoPoint)b, GeoVector.Invalid);
                        case Kind.Curve: return PointCurve((GeoPoint)a, (ICurve)b);
                        case Kind.Face: return PointFace((GeoPoint)a, (Face)b, preferredPoint);
                    }
                    break;
                case Kind.Curve:
                    switch (kb)
                    {
                        case Kind.Curve: return CurveCurve((ICurve)a, (ICurve)b, preferredPoint);
                        case Kind.Face: return CurveFace((ICurve)a, (Face)b, preferredPoint);
                    }
                    break;
                case Kind.Face:
                    return FaceFace((Face)a, (Face)b, preferredPoint);
            }
            return DistanceResult.Invalid;
        }

        private static DistanceResult PointCurve(GeoPoint p, ICurve curve)
        {
            if (curve is Line line)
            {
                return Make(p, Geometry.DropPL(p, line.StartPoint, line.StartDirection), GeoVector.Invalid);
            }
            if (curve is Ellipse elli && elli.IsCircle)
            {
                GeoVector u = elli.Plane.FootPoint(p) - elli.Center;
                if (u.Length < Precision.eps) return DistanceResult.Invalid; // on the axis: all points of the circle have the same distance
                return Make(p, elli.Center + elli.Radius * u.Normalized, GeoVector.Invalid);
            }
            return Make(p, curve.PointAt(curve.PositionOf(p)), GeoVector.Invalid);
        }

        private static DistanceResult PointFace(GeoPoint p, Face face, GeoPoint preferredPoint)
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
                if (u.Length < Precision.eps) return DistanceResult.Invalid; // on the axis
                u.Norm();
                candidates = new GeoPoint[] { c + cyl.Radius * u, c - cyl.Radius * u };
            }
            else if (surface is ISphere sphere)
            {
                GeoVector u = p - sphere.Center;
                if (u.Length < Precision.eps) return DistanceResult.Invalid; // in the center
                u.Norm();
                candidates = new GeoPoint[] { sphere.Center + sphere.Radius * u, sphere.Center - sphere.Radius * u };
            }
            else
            {
                candidates = surface.PerpendicularFoot(p).Select(uv => surface.PointAt(uv)).ToArray();
            }
            if (candidates.Length == 0) return DistanceResult.Invalid;
            GeoPoint onFace = Closest(preferredPoint.IsValid ? preferredPoint : p, candidates);
            return Make(p, onFace, NormalAt(surface, onFace));
        }

        private static DistanceResult CurveCurve(ICurve c1, ICurve c2, GeoPoint preferredPoint)
        {
            if (c1 is Line l1 && c2 is Line l2)
            {
                if (Precision.SameDirection(l1.StartDirection, l2.StartDirection, false))
                {   // two parallel lines: the connection may slide along the lines
                    GeoVector d = Geometry.DropPL(l2.StartPoint, l1.StartPoint, l1.StartDirection) - l2.StartPoint;
                    if (d.Length < Precision.eps) return DistanceResult.Invalid; // identical lines
                    GeoPoint m = preferredPoint.IsValid ? preferredPoint : new GeoPoint(l1.PointAt(0.5), l2.PointAt(0.5));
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
                    GeoPoint onCircle;
                    if (preferredPoint.IsValid) onCircle = Closest(preferredPoint, new GeoPoint[] { circle.Center + circle.Radius * u.Normalized, circle.Center - circle.Radius * u.Normalized });
                    else onCircle = circle.Center + circle.Radius * u.Normalized;
                    if (c1 == line) return Make(onLine, onCircle, GeoVector.Invalid);
                    else return Make(onCircle, onLine, GeoVector.Invalid);
                }
            }
            // general case: Newton iteration starting at the preferred point
            double t1 = preferredPoint.IsValid ? c1.PositionOf(preferredPoint) : 0.5;
            double t2 = preferredPoint.IsValid ? c2.PositionOf(preferredPoint) : 0.5;
            if (MinDist(c1, ref t1, c2, ref t2))
            {
                GeoPoint sp = c1.PointAt(t1);
                GeoPoint ep = c2.PointAt(t2);
                if ((sp | ep) > Precision.eps) return Make(sp, ep, GeoVector.Invalid);
            }
            return DistanceResult.Invalid;
        }

        /// <summary>
        /// Newton iteration for a connection perpendicular to both curves, i.e. a critical point of the squared distance
        /// f(t1, t2) = |c1(t1) - c2(t2)|^2 / 2. In contrast to <see cref="Curves.NewtonMinDist"/> this uses the second
        /// derivatives (so it also converges when the tangents at the solution are parallel, e.g. coplanar circles) and
        /// has a limited number of steps (NewtonMinDist may loop forever when it does not converge).
        /// </summary>
        private static bool MinDist(ICurve curve1, ref double par1, ICurve curve2, ref double par2)
        {
            if (!(par1 >= -0.5 && par1 <= 1.5)) par1 = 0.5;
            if (!(par2 >= -0.5 && par2 <= 1.5)) par2 = 0.5;
            for (int i = 0; i < 50; i++)
            {
                Derivatives(curve1, par1, out GeoPoint p1, out GeoVector d1, out GeoVector dd1);
                Derivatives(curve2, par2, out GeoPoint p2, out GeoVector d2, out GeoVector dd2);
                GeoVector d = p1 - p2;
                // gradient and Hessian of f
                double g1 = d * d1, g2 = -(d * d2);
                double h11 = d1 * d1 + d * dd1, h12 = -(d1 * d2), h22 = d2 * d2 - d * dd2;
                double det = h11 * h22 - h12 * h12;
                if (Math.Abs(det) < 1e-14 * Math.Max(1.0, Math.Abs(h11 * h22))) return false;
                double dp1 = -(h22 * g1 - h12 * g2) / det;
                double dp2 = -(h11 * g2 - h12 * g1) / det;
                par1 += dp1;
                par2 += dp2;
                if (curve1.IsClosed) par1 -= Math.Floor(par1);
                if (curve2.IsClosed) par2 -= Math.Floor(par2);
                if (par1 < -1 || par1 > 2 || par2 < -1 || par2 > 2) return false; // diverging
                if (Math.Abs(dp1) < 1e-10 && Math.Abs(dp2) < 1e-10) return true;
            }
            return false;
        }

        private static void Derivatives(ICurve curve, double par, out GeoPoint point, out GeoVector deriv1, out GeoVector deriv2)
        {
            if (curve.TryPointDeriv2At(par, out point, out deriv1, out deriv2)) return;
            point = curve.PointAt(par);
            deriv1 = curve.DirectionAt(par);
            const double h = 1e-6;
            deriv2 = (1.0 / (2 * h)) * (curve.DirectionAt(par + h) - curve.DirectionAt(par - h));
        }

        private static DistanceResult CurveFace(ICurve curve, Face face, GeoPoint preferredPoint)
        {
            ISurface surface = face.Surface;
            if (curve is Line line)
            {
                GeoVector ld = line.StartDirection;
                GeoPoint onLine = preferredPoint.IsValid ? Geometry.DropPL(preferredPoint, line.StartPoint, ld) : line.PointAt(0.5);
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
                        if (u.Length < Precision.eps) return DistanceResult.Invalid; // the line is the axis of the cylinder
                        (GeoPoint _, GeoPoint onCyl) = RadialPair(onLine, 0.0, c, cyl.Radius, u, preferredPoint);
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
                        (GeoPoint _, GeoPoint onCyl) = RadialPair(q, 0.0, c, cyl.Radius, u, preferredPoint);
                        return Make(q, onCyl, u);
                    }
                }
                if (surface is ISphere sphere)
                {
                    GeoPoint q = Geometry.DropPL(sphere.Center, line.StartPoint, ld);
                    GeoVector u = sphere.Center - q;
                    if (u.Length < Precision.eps) return DistanceResult.Invalid; // the line passes through the center
                    (GeoPoint _, GeoPoint onSphere) = RadialPair(q, 0.0, sphere.Center, sphere.Radius, u, preferredPoint);
                    return Make(q, onSphere, u);
                }
                return DistanceResult.Invalid;
            }
            if (surface is PlaneSurface pls)
            {
                GeoVector n = pls.Normal;
                GeoPoint onCurve;
                if (curve.GetPlanarState() == PlanarState.Planar && Precision.SameDirection(curve.GetPlane().Normal, n, false))
                {   // a planar curve parallel to the plane: all points have the same distance
                    onCurve = preferredPoint.IsValid ? curve.PointAt(curve.PositionOf(preferredPoint)) : curve.StartPoint;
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
                    if (preferredPoint.IsValid) onCurve = Closest(preferredPoint, candidates);
                    else onCurve = candidates.OrderBy(p => Math.Abs(pls.Plane.Distance(p))).First();
                }
                return Make(onCurve, pls.Plane.FootPoint(onCurve), n);
            }
            return DistanceResult.Invalid;
        }

        private static int SurfaceRank(ISurface surface)
        {
            if (surface is PlaneSurface) return 0;
            if (surface is ICylinder) return 1;
            if (surface is ISphere) return 2;
            return 3;
        }

        private static DistanceResult FaceFace(Face f1, Face f2, GeoPoint preferredPoint)
        {
            if (SurfaceRank(f1.Surface) > SurfaceRank(f2.Surface)) return FaceFace(f2, f1, preferredPoint).Reversed();
            ISurface s1 = f1.Surface;
            ISurface s2 = f2.Surface;
            if (s1 is PlaneSurface ps1)
            {
                Plane pln = ps1.Plane;
                GeoVector n = ps1.Normal;
                if (s2 is PlaneSurface ps2)
                {
                    if (!Precision.SameDirection(n, ps2.Normal, false)) return DistanceResult.Invalid; // intersecting planes
                    GeoPoint sp = pln.FootPoint(preferredPoint.IsValid ? preferredPoint : SomePointOnFace(f1));
                    return Make(sp, ps2.Plane.FootPoint(sp), n, DistanceFreedom.Plane);
                }
                if (s2 is ICylinder cyl)
                {
                    Axis axis = cyl.Axis;
                    if (!Precision.IsPerpendicular(n, axis.Direction, false)) return DistanceResult.Invalid;
                    GeoPoint c = Geometry.DropPL(preferredPoint.IsValid ? preferredPoint : SomePointOnFace(f2), axis.Location, axis.Direction);
                    GeoPoint onPlane = pln.FootPoint(c);
                    GeoVector u = c - onPlane;
                    if (u.Length < Precision.eps) u = n; // the axis lies in the plane
                    (GeoPoint _, GeoPoint onCyl) = RadialPair(onPlane, 0.0, c, cyl.Radius, u, preferredPoint);
                    return Make(onPlane, onCyl, u, DistanceFreedom.Line, axis.Direction);
                }
                if (s2 is ISphere sphere)
                {
                    GeoPoint onPlane = pln.FootPoint(sphere.Center);
                    GeoVector u = sphere.Center - onPlane;
                    if (u.Length < Precision.eps) u = n;
                    (GeoPoint _, GeoPoint onSphere) = RadialPair(onPlane, 0.0, sphere.Center, sphere.Radius, u, preferredPoint);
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
                        GeoPoint c1 = Geometry.DropPL(preferredPoint.IsValid ? preferredPoint : SomePointOnFace(f1), ax1.Location, ax1.Direction);
                        GeoPoint c2 = Geometry.DropPL(c1, ax2.Location, ax2.Direction);
                        GeoVector u = c2 - c1;
                        if (u.Length < Precision.eps)
                        {   // coaxial cylinders: the wall thickness or, for the same radius, the diameter
                            GeoVector radial = GeoVector.NullVector;
                            if (preferredPoint.IsValid) radial = preferredPoint - c1;
                            if (radial.Length < Precision.eps) radial = SomePerpendicular(ax1.Direction);
                            radial.Norm();
                            if (Math.Abs(cyl1.Radius - cyl2.Radius) < Precision.eps)
                                return Make(c1 - cyl1.Radius * radial, c1 + cyl1.Radius * radial, radial);
                            return Make(c1 + cyl1.Radius * radial, c1 + cyl2.Radius * radial, radial);
                        }
                        (GeoPoint sp, GeoPoint ep) = RadialPair(c1, cyl1.Radius, c2, cyl2.Radius, u, preferredPoint);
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
                        (GeoPoint sp, GeoPoint ep) = RadialPair(c1, cyl1.Radius, c2, cyl2.Radius, u, preferredPoint);
                        return Make(sp, ep, u);
                    }
                }
                if (s2 is ISphere sphere)
                {
                    GeoPoint c1 = Geometry.DropPL(sphere.Center, ax1.Location, ax1.Direction);
                    GeoVector u = sphere.Center - c1;
                    if (u.Length < Precision.eps) return DistanceResult.Invalid; // center on the axis
                    (GeoPoint sp, GeoPoint ep) = RadialPair(c1, cyl1.Radius, sphere.Center, sphere.Radius, u, preferredPoint);
                    return Make(sp, ep, u);
                }
            }
            else if (s1 is ISphere sph1 && s2 is ISphere sph2)
            {
                GeoVector u = sph2.Center - sph1.Center;
                if (u.Length < Precision.eps)
                {   // concentric spheres
                    GeoVector radial = preferredPoint.IsValid ? preferredPoint - sph1.Center : GeoVector.XAxis;
                    if (radial.Length < Precision.eps) radial = GeoVector.XAxis;
                    radial.Norm();
                    return Make(sph1.Center + sph1.Radius * radial, sph1.Center + sph2.Radius * radial, radial);
                }
                (GeoPoint sp, GeoPoint ep) = RadialPair(sph1.Center, sph1.Radius, sph2.Center, sph2.Radius, u, preferredPoint);
                return Make(sp, ep, u);
            }
            // general surfaces: numerical search within the domains of the faces
            GeoPoint2D uv1 = preferredPoint.IsValid ? s1.PositionOf(preferredPoint) : f1.Domain.GetCenter();
            GeoPoint2D uv2 = preferredPoint.IsValid ? s2.PositionOf(preferredPoint) : f2.Domain.GetCenter();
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
