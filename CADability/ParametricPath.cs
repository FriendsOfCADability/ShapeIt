using CADability.Curve2D;
using CADability.GeoObject;
using MathNet.Numerics.LinearAlgebra;
using System;
using System.Collections.Generic;
using System.Linq;

namespace CADability
{
    /// <summary>
    /// Modifies distances and radii of a <see cref="Path"/>, which consists of lines and circular arcs. This is for paths what
    /// <see cref="Parametric"/> is for shells: the number and the order of the curves is preserved.
    /// <para>
    /// The curves are described by their unbounded geometry (lines by direction and offset, arcs by center and radius). The conditions, which
    /// are fulfilled in the original path, are also fulfilled in the result: tangential and perpendicular connections, right angles of two lines
    /// which are connected by an arc (rounding or cove) and lines, which are parts of the same infinite line. The vertices are
    /// calculated from the modified unbounded curves.
    /// </para>
    /// <para>
    /// A modification affects as few curves as possible: first only the curves to modify and the arcs, which depend on them, may change. Only if this
    /// is not possible, the connected curves are successively also released.
    /// </para>
    /// This description applies to planar paths. Paths, which are not planar, are handled by <see cref="Spatial"/>: most modifications only
    /// need the plane of two connected lines or no plane at all. Bands are only available for planar paths.
    /// The original path is never changed. All modifying methods refer to the original path and return a new path, or null, if the
    /// modification is not possible. To combine modifications, create a new ParametricPath from the result.
    /// </summary>
    public partial class ParametricPath
    {
        /// <summary>
        /// How two consecutive curves of the path are connected
        /// </summary>
        public enum Joint
        {
            /// <summary>No condition other than the common point</summary>
            Connected,
            /// <summary>Same (or opposite) direction in the common point</summary>
            Tangential,
            /// <summary>Right angle in the common point</summary>
            Perpendicular
        }
        /// <summary>
        /// Which side moves when a distance is modified
        /// </summary>
        public enum DistanceMode
        {
            /// <summary>The second curve moves, the first one stays fixed</summary>
            MoveSecond,
            /// <summary>Both curves move by half of the difference</summary>
            Symmetric,
            /// <summary>The first curve moves, the second one stays fixed</summary>
            MoveFirst
        }
        /// <summary>
        /// The points between which the distance of two arcs is measured. Has no meaning for lines.
        /// </summary>
        public enum ArcDistance
        {
            /// <summary>From center to center</summary>
            Centers,
            /// <summary>Between the outermost points, e.g. the total length of a slotted hole</summary>
            Overall
        }

        /// <summary>
        /// A condition which must evaluate to 0. It depends on the parameters of the curves in <see cref="Curves"/>.
        /// </summary>
        private class Condition
        {
            public int[] Curves;
            public Func<double[], double> Evaluate;
            public bool Alignment; // two lines are parts of the same infinite line
            public double Tolerance; // the original path only fulfills the conditions with a certain precision
        }

        private const double angularPrecision = 1e-4; // to recognize tangential and perpendicular connections
        private const double solverPrecision = 1e-9; // in normalized coordinates
        private const int homotopySteps = 8; // number of steps from the original to the modified values
        private const int maxRings = 12; // limits the propagation to connected curves

        private readonly Path path; // the original path
        private readonly Plane plane; // the plane of the path, all 2d calculation is done in this plane
        private readonly int count; // number of curves
        private readonly bool closed;
        // normalized 2d coordinates: (p - origin) / size, so that angles and lengths are of similar magnitude
        private readonly GeoPoint2D origin;
        private readonly double size;
        private readonly bool[] isArc;
        // Three parameters for each curve. Lines: angle of the direction, offset from the reference point to the left, unused. Arcs: center.x, center.y, radius
        private readonly double[] original;
        private readonly GeoPoint2D[] reference; // lines only: the middle point of the original line
        private readonly double[] sweep; // arcs only: signed sweep angle
        private readonly GeoPoint2D[] startPoint, endPoint; // normalized
        private readonly Joint[] joints; // joints[i] connects curve i with the following curve
        private readonly double[] jointSide; // discriminates between two possible solutions for the common point
        private readonly List<Condition> conditions;

        private ParametricPath(Path path)
        {
            this.path = path;
            plane = path.GetPlane();
            count = path.CurveCount;
            closed = path.IsClosed;
            BoundingRect ext = BoundingRect.EmptyBoundingRect;
            for (int i = 0; i < count; i++) ext.MinMax(path.Curve(i).GetProjectedCurve(plane).GetExtent());
            origin = ext.GetCenter();
            size = Math.Max(ext.Width, ext.Height);
            isArc = new bool[count];
            original = new double[3 * count];
            reference = new GeoPoint2D[count];
            sweep = new double[count];
            startPoint = new GeoPoint2D[count];
            endPoint = new GeoPoint2D[count];
            for (int i = 0; i < count; i++)
            {
                ICurve curve = path.Curve(i);
                startPoint[i] = Normalize(curve.StartPoint);
                endPoint[i] = Normalize(curve.EndPoint);
                if (curve is Ellipse arc)
                {
                    isArc[i] = true;
                    GeoPoint2D center = Normalize(arc.Center);
                    original[3 * i] = center.x;
                    original[3 * i + 1] = center.y;
                    original[3 * i + 2] = arc.MajorRadius / size;
                    sweep[i] = arc.Plane.Normal * plane.Normal > 0 ? arc.SweepParameter : -arc.SweepParameter;
                }
                else
                {
                    GeoVector2D dir = endPoint[i] - startPoint[i];
                    original[3 * i] = Math.Atan2(dir.y, dir.x);
                    reference[i] = new GeoPoint2D(startPoint[i], endPoint[i]);
                }
            }
            joints = new Joint[count > 1 ? (closed ? count : count - 1) : 0];
            jointSide = new double[joints.Length];
            conditions = new List<Condition>();
            for (int i = 0; i < joints.Length; i++) AddJoint(i);
            AddRightAnglesAcrossArcs();
            AddAlignments();
            SetTolerance(conditions);
        }

        /// <summary>
        /// For <see cref="Spatial"/>: only the members, which don't refer to the plane, are initialized
        /// </summary>
        private ParametricPath(Path path, bool spatial)
        {
            this.path = path;
            count = path.CurveCount;
            closed = path.IsClosed;
            size = 1.0;
            isArc = path.Curves.Select(c => c is Ellipse).ToArray();
            sweep = path.Curves.Select(c => c is Ellipse arc ? Math.Abs(arc.SweepParameter) : 0.0).ToArray();
            joints = new Joint[closed ? count : count - 1];
            for (int i = 0; i < joints.Length; i++)
            {
                GeoVector dir1 = path.Curve(i).EndDirection.Normalized, dir2 = path.Curve(Next(i)).StartDirection.Normalized;
                joints[i] = (dir1 ^ dir2).Length < angularPrecision ? Joint.Tangential : Math.Abs(dir1 * dir2) < angularPrecision ? Joint.Perpendicular : Joint.Connected;
            }
            conditions = new List<Condition>();
        }

        /// <summary>
        /// Creates a ParametricPath for the provided path. Returns null, if this kind of path is not supported: it
        /// may only contain lines, circular arcs and polylines and must not be straight. Polylines (and other composed curves) are decomposed into their lines, in this
        /// case <see cref="Path"/> is a flattened clone of the provided path. All indices refer to <see cref="Path"/>.
        /// </summary>
        /// <param name="path">The path to modify, it will not be changed</param>
        /// <returns>The ParametricPath or null</returns>
        public static ParametricPath Create(Path path)
        {
            if (path == null || path.CurveCount == 0) return null;
            if (path.Curves.Any(c => c.IsComposed))
            {
                Path flattened = (Path)path.Clone();
                flattened.Flatten();
                flattened.CopyAttributes(path);
                path = flattened;
                if (path.CurveCount == 0) return null;
            }
            for (int i = 0; i < path.CurveCount; i++)
            {
                ICurve curve = path.Curve(i);
                if (!(curve is Line) && !(curve is Ellipse ellipse && ellipse.IsCircle)) return null;
                if (curve.Length < Precision.eps) return null;
            }
            // a straight path has no defined plane, although GetPlanarState may return Planar
            if (path.Curves.All(c => c is Line && Precision.SameDirection(c.StartDirection, path.StartDirection, false))) return null;
            if (path.GetPlanarState() != PlanarState.Planar) return new Spatial(path);
            return new ParametricPath(path);
        }

        #region properties of the original path
        /// <summary>
        /// The original path. This is the path provided to <see cref="Create(Path)"/> or a flattened clone of it. Must not be modified.
        /// </summary>
        public Path Path => path;

        /// <summary>false: the curves don't have a common plane, some modifications are not available</summary>
        public virtual bool IsPlanar => true;

        /// <summary>
        /// The normal of the plane of the path. If the path is not planar, it is the normal of a plane, which contains the first curve and
        /// the second (parallel) line or, if there is no second curve, an adjacent curve
        /// </summary>
        public virtual GeoVector GetNormal(int first, int second = -1) => plane.Normal;

        /// <summary>The number of curves in the path</summary>
        public int Count => count;

        /// <summary>
        /// The kind of connection between the curve with the provided index and the following curve. In a closed path the first curve
        /// follows the last one.
        /// </summary>
        public Joint GetJoint(int index) => joints[index];

        /// <summary>
        /// The indices of all other lines, which are parts of the same infinite line as the line with the provided index. These lines are moved together.
        /// </summary>
        public IEnumerable<int> GetAlignedLines(int index)
        {
            return conditions.Where(c => c.Alignment && c.Curves.Contains(index)).Select(c => c.Curves[0] == index ? c.Curves[1] : c.Curves[0]).Distinct();
        }

        /// <summary>
        /// Returns the distance of two parallel lines or of two arcs, NaN if there is no such distance.
        /// </summary>
        public double GetDistance(int first, int second, ArcDistance arcDistance = ArcDistance.Centers)
        {
            return TryGetDistance(first, second, arcDistance, out double distance, out _) ? distance : double.NaN;
        }

        /// <summary>
        /// Returns the distance of two parallel lines or of two arcs and the (normalized) direction from the first to the second curve.
        /// </summary>
        /// <returns>false, if there is no such distance</returns>
        public virtual bool TryGetDistance(int first, int second, ArcDistance arcDistance, out double distance, out GeoVector direction)
        {
            bool ok = TryGetDistance2D(first, second, arcDistance, out distance, out GeoVector2D direction2d);
            direction = ok ? plane.ToGlobal(direction2d) : GeoVector.NullVector;
            return ok;
        }

        private bool TryGetDistance2D(int first, int second, ArcDistance arcDistance, out double distance, out GeoVector2D direction)
        {
            distance = double.NaN;
            direction = GeoVector2D.NullVector;
            if (first == second || isArc[first] != isArc[second]) return false;
            if (isArc[first])
            {
                direction = Center(original, second) - Center(original, first);
                double length = direction.Length;
                if (length * size < Precision.eps) return false; // concentric
                direction = (1.0 / length) * direction;
                if (arcDistance == ArcDistance.Overall)
                {
                    if (!ArcContains(first, -direction) || !ArcContains(second, direction)) return false;
                    length += original[3 * first + 2] + original[3 * second + 2];
                }
                distance = length * size;
            }
            else
            {
                GeoVector2D normal = Normal(original, first);
                if (Math.Abs(normal * Direction(original, second)) > angularPrecision) return false;
                double offset = normal * (reference[second] - reference[first]);
                if (Math.Abs(offset) * size < Precision.eps) return false;
                direction = Math.Sign(offset) * normal;
                distance = Math.Abs(offset) * size;
            }
            return true;
        }

        private bool ArcContains(int index, GeoVector2D direction)
        {
            GeoVector2D start = startPoint[index] - Center(original, index);
            double angle = PositiveAngle(Math.Sign(sweep[index]) * (Math.Atan2(direction.y, direction.x) - Math.Atan2(start.y, start.x)));
            return angle <= Math.Abs(sweep[index]) + 1e-9 || angle > 2 * Math.PI - 1e-9;
        }

        /// <summary>
        /// The index of the curve, which is closest to the provided point
        /// </summary>
        public virtual int GetClosestCurve(GeoPoint point) => GetClosestCurve(new Axis(point, plane.Normal), out _);

        /// <summary>
        /// Finds the curve, which is closest to the intersection point of the provided beam (e.g. the mouse position) with the plane of the path.
        /// If the path is not planar, it is the curve closest to the beam.
        /// </summary>
        /// <param name="beam">The beam</param>
        /// <param name="point">The point on the curve</param>
        /// <returns>The index of the curve or -1, if the beam is parallel to the plane</returns>
        public virtual int GetClosestCurve(Axis beam, out GeoPoint point)
        {
            point = GeoPoint.Invalid;
            double slope = beam.Direction.Normalized * plane.Normal;
            if (Math.Abs(slope) < 1e-3) return -1;
            GeoPoint2D p = Normalize(beam.Location + (((plane.Location - beam.Location) * plane.Normal) / slope) * beam.Direction.Normalized);
            int found = -1;
            double minDistance = double.MaxValue;
            GeoPoint2D closest = p;
            for (int i = 0; i < count; i++)
            {
                GeoPoint2D onCurve;
                if (isArc[i])
                {
                    GeoVector2D radial = p - Center(original, i);
                    if (radial.Length > 1e-9 && ArcContains(i, radial)) onCurve = Center(original, i) + (original[3 * i + 2] / radial.Length) * radial;
                    else onCurve = (p | startPoint[i]) < (p | endPoint[i]) ? startPoint[i] : endPoint[i];
                }
                else
                {
                    GeoVector2D dir = endPoint[i] - startPoint[i];
                    double par = Math.Max(0.0, Math.Min(1.0, ((p - startPoint[i]) * dir) / (dir * dir)));
                    onCurve = startPoint[i] + par * dir;
                }
                double distance = p | onCurve;
                if (distance < minDistance)
                {
                    minDistance = distance;
                    found = i;
                    closest = onCurve;
                }
            }
            point = ToGlobal(closest);
            return found;
        }
        #endregion

        #region proposals for modifications
        /// <summary>
        /// A distance which can be modified, see <see cref="GetDistanceProposals(int)"/>
        /// </summary>
        public class DistanceProposal
        {
            /// <summary>Index of the first curve</summary>
            public int First { get; internal set; }
            /// <summary>Index of the second curve</summary>
            public int Second { get; internal set; }
            /// <summary>How the distance of two arcs is measured</summary>
            public ArcDistance ArcDistance { get; internal set; }
            /// <summary>The preferred way to modify the distance</summary>
            public DistanceMode Mode { get; internal set; }
            /// <summary>The current distance</summary>
            public double Distance { get; internal set; }
        }

        /// <summary>
        /// Is this arc the rounding or the cove of a corner (and not the end of a slotted hole)? Usually the radius of such an arc
        /// is changed while the two lines keep their position.
        /// </summary>
        public virtual bool IsCorner(int index)
        {
            if (!isArc[index] || !TryGetNeighbours(index, out int previous, out int next)) return false;
            if (isArc[previous] || isArc[next] || previous == next) return false;
            double cos = Math.Abs(Direction(original, previous) * Direction(original, next));
            if (cos < angularPrecision) return true;
            if (cos > 1 - angularPrecision * angularPrecision || Math.Abs(sweep[index]) >= Math.PI) return false;
            // two arcs, which are connected by two lines, are a slotted hole, even if the lines are not parallel
            return !(closed && count == 4 && isArc[(index + 2) % count]);
        }

        /// <summary>
        /// The indices of all arcs with the same radius as the provided arc, including this arc
        /// </summary>
        public int[] GetArcsWithSameRadius(int index)
        {
            return Enumerable.Range(0, count).Where(i => isArc[i] && Math.Abs(((Ellipse)path.Curve(i)).MajorRadius - ((Ellipse)path.Curve(index)).MajorRadius) < Precision.eps).ToArray();
        }

        /// <summary>
        /// Returns the distances, which the user might want to modify when he selects the curve with the provided index. For a line these are the distance
        /// of the two parallel lines, which it connects (its length without the roundings), and the distances to parallel lines, the closest first.
        /// For arcs, which are not corners, and for the lines between such arcs, it is the distance of the arcs. Only distances are
        /// returned, which can actually be modified.
        /// </summary>
        public virtual List<DistanceProposal> GetDistanceProposals(int index)
        {
            List<DistanceProposal> res = new List<DistanceProposal>();
            if (isArc[index])
            {
                if (IsCorner(index)) return res;
                for (int i = 0; i < count; i++)
                {
                    if (i != index && isArc[i] && !IsCorner(i)) AddArcProposals(res, i, index, DistanceMode.MoveSecond);
                }
                return res;
            }
            if (TryGetNeighbours(index, out int previousArc, out int nextArc) && isArc[previousArc] && isArc[nextArc]
                && previousArc != nextArc && !IsCorner(previousArc) && !IsCorner(nextArc)) AddArcProposals(res, previousArc, nextArc, DistanceMode.MoveSecond);
            int previous = ConnectedLine(index, false), next = ConnectedLine(index, true);
            if (previous >= 0 && next >= 0) AddProposal(res, previous, next, ArcDistance.Centers, DistanceMode.Symmetric);
            HashSet<int> handled = new HashSet<int>();
            foreach (int i in Enumerable.Range(0, count).Where(i => !isArc[i] && !double.IsNaN(GetDistance(i, index)))
                .OrderBy(i => Math.Round(GetDistance(i, index) / Precision.eps)).ThenBy(i => reference[i] | reference[index]))
            {
                if (handled.Contains(i)) continue;
                handled.Add(i);
                handled.UnionWith(GetAlignedLines(i)); // one proposal is sufficient, because aligned lines move together
                AddProposal(res, i, index, ArcDistance.Centers, DistanceMode.MoveSecond);
            }
            return res;
        }

        private void AddArcProposals(List<DistanceProposal> res, int first, int second, DistanceMode mode)
        {
            AddProposal(res, first, second, ArcDistance.Overall, mode);
            AddProposal(res, first, second, ArcDistance.Centers, mode);
        }

        private void AddProposal(List<DistanceProposal> res, int first, int second, ArcDistance arcDistance, DistanceMode mode)
        {
            double distance = GetDistance(first, second, arcDistance);
            if (double.IsNaN(distance)) return;
            if (ModifyDistance(first, second, 1.001 * distance, mode, arcDistance) == null
                && ModifyDistance(first, second, 0.999 * distance, mode, arcDistance) == null) return;
            res.Add(new DistanceProposal { First = first, Second = second, ArcDistance = arcDistance, Mode = mode, Distance = distance });
        }

        /// <summary>The line, which is connected to the provided line directly or via a corner arc, -1 if there is none</summary>
        private int ConnectedLine(int index, bool forward)
        {
            int i = index;
            for (int k = 0; k < 2; k++)
            {
                if (!closed && i == (forward ? count - 1 : 0)) return -1;
                i = forward ? Next(i) : (i + count - 1) % count;
                if (!isArc[i]) return i;
                if (!IsCorner(i)) return -1;
            }
            return -1;
        }

        /// <summary>
        /// Checks, whether the radius of the provided arcs can be modified this way
        /// </summary>
        /// <param name="arcs">Indices of the arcs</param>
        /// <param name="keepCenter">see <see cref="ModifyRadius(IEnumerable{int}, double, bool)"/></param>
        /// <param name="centerMoves">true, if the center of at least one of the arcs moves</param>
        public bool CanModifyRadius(int[] arcs, bool keepCenter, out bool centerMoves)
        {
            centerMoves = false;
            if (arcs.Length == 0 || arcs.Any(i => !isArc[i])) return false;
            double radius = ((Ellipse)path.Curve(arcs[0])).MajorRadius;
            Path result = ModifyRadius(arcs, 1.001 * radius, keepCenter) ?? ModifyRadius(arcs, 0.999 * radius, keepCenter);
            if (result == null) return false;
            centerMoves = arcs.Any(i => (((Ellipse)result.Curve(i)).Center | ((Ellipse)path.Curve(i)).Center) > 1e-6 * radius);
            return true;
        }
        #endregion

        #region modifications
        /// <summary>
        /// Modifies the distance of two parallel lines or of two arcs.
        /// </summary>
        /// <param name="first">Index of the first curve</param>
        /// <param name="second">Index of the second curve</param>
        /// <param name="distance">The new distance</param>
        /// <param name="mode">Which curves are moved</param>
        /// <param name="arcDistance">How the distance of arcs is measured</param>
        /// <param name="moreFirst">More curves, which are moved (or stay fixed) together with the first curve</param>
        /// <param name="moreSecond">More curves, which are moved (or stay fixed) together with the second curve</param>
        /// <returns>The modified path or null, if not possible</returns>
        public virtual Path ModifyDistance(int first, int second, double distance, DistanceMode mode = DistanceMode.MoveSecond,
            ArcDistance arcDistance = ArcDistance.Centers, IEnumerable<int> moreFirst = null, IEnumerable<int> moreSecond = null)
        {
            if (!(distance > 0) || double.IsInfinity(distance)) return null;
            if (!TryGetDistance2D(first, second, arcDistance, out double currentDistance, out GeoVector2D direction)) return null;
            double difference = distance - currentDistance;
            double secondPart = mode == DistanceMode.MoveSecond ? 1.0 : mode == DistanceMode.Symmetric ? 0.5 : 0.0;
            GeoVector2D moveFirst = (-(1.0 - secondPart) * difference) * direction;
            GeoVector2D moveSecond = (secondPart * difference) * direction;
            Dictionary<int, GeoVector2D> toMove = new Dictionary<int, GeoVector2D>();
            if (moreFirst != null) foreach (int i in moreFirst) toMove[i] = moveFirst;
            if (moreSecond != null) foreach (int i in moreSecond) toMove[i] = moveSecond;
            toMove[first] = moveFirst;
            toMove[second] = moveSecond;
            return MoveCurves(toMove);
        }

        /// <summary>
        /// Moves the curves with the provided indices. Curves with a null vector stay fixed, all other curves are adapted, if necessary.
        /// Moving a line in its own direction has no effect.
        /// </summary>
        /// <param name="toMove">The indices of the curves and the movement in the plane of the path</param>
        /// <returns>The modified path or null, if not possible</returns>
        public virtual Path MoveCurves(Dictionary<int, GeoVector> toMove)
        {
            return MoveCurves(toMove.ToDictionary(kv => kv.Key, kv => plane.Project(kv.Value)));
        }

        private Path MoveCurves(Dictionary<int, GeoVector2D> toMove)
        {
            Dictionary<int, double> targets = new Dictionary<int, double>();
            foreach (KeyValuePair<int, GeoVector2D> kv in toMove)
            {
                int v = 3 * kv.Key;
                GeoVector2D move = (1.0 / size) * kv.Value;
                if (isArc[kv.Key])
                {
                    targets[v] = original[v] + move.x;
                    targets[v + 1] = original[v + 1] + move.y;
                    targets[v + 2] = original[v + 2];
                }
                else
                {
                    targets[v] = original[v];
                    targets[v + 1] = original[v + 1] + Normal(original, kv.Key) * move;
                }
            }
            return Modify(new HashSet<int>(toMove.Keys), targets);
        }

        /// <summary>
        /// Modifies the radius of one or more arcs. If an arc is a bend of a band (see <see cref="GetBand"/>), the opposite arc is modified by the same
        /// amount, so that the width of the band is preserved, see <see cref="GetCoupledArcs"/>.
        /// </summary>
        /// <param name="arcs">Indices of the arcs</param>
        /// <param name="radius">The new radius for all these arcs</param>
        /// <param name="keepCenter">true: the centers stay fixed and the connected curves are adapted (e.g. the end of a slotted hole),
        /// false: the connected curves stay on their infinite lines or circles and the centers move (e.g. the rounding of a corner)</param>
        /// <returns>The modified path or null, if not possible</returns>
        public virtual Path ModifyRadius(IEnumerable<int> arcs, double radius, bool keepCenter)
        {
            HashSet<int> toModify = new HashSet<int>(arcs);
            if (toModify.Count == 0 || toModify.Any(i => !isArc[i]) || !(radius > Precision.eps) || double.IsInfinity(radius)) return null;
            Dictionary<int, double> newRadius = toModify.ToDictionary(i => i, i => radius / size);
            foreach (KeyValuePair<int, int> coupled in FindCoupledArcs(toModify))
            {
                newRadius[coupled.Key] = original[3 * coupled.Key + 2] + radius / size - original[3 * coupled.Value + 2];
                if (newRadius[coupled.Key] * size < Precision.eps) return null;
                toModify.Add(coupled.Key);
            }
            Dictionary<int, double> targets = new Dictionary<int, double>();
            foreach (int i in toModify)
            {
                targets[3 * i + 2] = newRadius[i];
                if (keepCenter)
                {
                    targets[3 * i] = original[3 * i];
                    targets[3 * i + 1] = original[3 * i + 1];
                }
            }
            return Modify(toModify, targets);
        }

        /// <summary>
        /// The arcs, which are modified together with the provided arcs by <see cref="ModifyRadius"/>: the opposite arcs of the bends of a band
        /// and the adjoining parts of the same circles. The provided arcs are not contained in the result.
        /// </summary>
        public virtual int[] GetCoupledArcs(IEnumerable<int> arcs)
        {
            return FindCoupledArcs(new HashSet<int>(arcs)).Keys.ToArray();
        }

        /// <summary>The key is the coupled arc, the value is the arc, to which it is coupled</summary>
        private Dictionary<int, int> FindCoupledArcs(HashSet<int> arcs)
        {
            Dictionary<int, int> res = new Dictionary<int, int>();
            foreach (int arc in arcs)
            {
                List<int> segment = GetSegment(arc);
                IEnumerable<int> coupled = segment;
                Band band = GetBand(arc, GeoPoint.Invalid);
                // a sector of a ring is not a bend, its two radii are independent
                if (band != null && band.Second.Length > segment.Count) coupled = coupled.Concat(band.First.Where(i => TryGetOffset(arc, i, out double left)
                    && Math.Abs(Math.Abs(left) * size - band.Width) < 1e-5 * size));
                foreach (int i in coupled) if (!arcs.Contains(i)) res[i] = arc;
            }
            return res;
        }
        #endregion

        #region bands
        /// <summary>
        /// A part of the path, where two sides run in a constant distance: parallel lines and concentric arcs, which are tangentially
        /// connected, see <see cref="GetBand(int, GeoPoint)"/>
        /// </summary>
        public class Band
        {
            /// <summary>The curves of the opposite side</summary>
            public int[] First { get; internal set; }
            /// <summary>The curves of the side, which contains the selected curve</summary>
            public int[] Second { get; internal set; }
            /// <summary>The current width</summary>
            public double Width { get; internal set; }
            /// <summary>A point on the first side, opposite to <see cref="SecondPoint"/></summary>
            public GeoPoint FirstPoint { get; internal set; }
            /// <summary>A point on the selected curve</summary>
            public GeoPoint SecondPoint { get; internal set; }
            internal double Side; // +1: the other side is to the left of each curve, -1: to the right
            internal List<(int arc, bool secondAtStart)> Caps = new List<(int arc, bool secondAtStart)>(); // half circles at the ends
        }

        /// <summary>
        /// A position, where the path can be extended like a telescope, see <see cref="GetTelescope(int, GeoPoint)"/>
        /// </summary>
        public class Telescope
        {
            /// <summary>The selected line or arc, its length or angle is modified</summary>
            public int Index { get; internal set; }
            /// <summary>The opposite line or arc, which is modified by the same amount, -1 for a simple open path</summary>
            public int Opposite { get; internal set; }
            /// <summary>false: two parallel lines are extended, true: the angle of two concentric arcs is modified</summary>
            public bool IsBend { get; internal set; }
            /// <summary>The selected curve together with the adjoining parts of the same line or circle</summary>
            public int[] Segment { get; internal set; }
            /// <summary>The length or the angle of <see cref="Segment"/></summary>
            public double Value { get; internal set; }
            /// <summary>The curves of the part, which stays fixed with <see cref="DistanceMode.MoveSecond"/></summary>
            public int[] First { get; internal set; }
            /// <summary>The curves of the part, which moves with <see cref="DistanceMode.MoveSecond"/>, this is the shorter part</summary>
            public int[] Second { get; internal set; }
            /// <summary>true: <see cref="Second"/> follows the end of the selected curve, false: it precedes its start</summary>
            public bool SecondAtEnd { get; internal set; }
            internal bool[] NodesAtEnd; // closed paths, which are not planar: these vertices follow the end of the selected line
        }

        private int Previous(int i) => (i + count - 1) % count;

        /// <summary>Is there a tangential connection without reversal to the following curve?</summary>
        internal virtual bool IsSmooth(int i)
        {
            return i < joints.Length && joints[i] == Joint.Tangential && DirectionAt(i, true) * DirectionAt(Next(i), false) > 0;
        }

        /// <summary>Is the following curve a part of the same line or circle?</summary>
        internal virtual bool IsContinued(int i)
        {
            int j = Next(i);
            return i != j && IsSmooth(i) && isArc[i] == isArc[j] && (!isArc[i] || (jointSide[i] == 0 && sweep[i] * sweep[j] > 0));
        }

        /// <summary>The curve together with the adjoining parts of the same line or circle in the order of the path</summary>
        private List<int> GetSegment(int i)
        {
            List<int> res = new List<int> { i };
            while (res.Count < count && IsContinued(res[res.Count - 1])) res.Add(Next(res[res.Count - 1]));
            while (res.Count < count && (closed || res[0] > 0) && IsContinued(Previous(res[0]))) res.Insert(0, Previous(res[0]));
            return res;
        }

        /// <summary>
        /// Checks whether j is an offset curve of i with the opposite orientation (two parallel lines or two concentric arcs).
        /// </summary>
        /// <param name="left">Distance from i to j, positive if j is on the left side of i. The same value holds for i relative to j</param>
        private bool TryGetOffset(int i, int j, out double left)
        {
            left = 0.0;
            if (i == j || isArc[i] != isArc[j]) return false;
            if (isArc[i])
            {
                if (sweep[i] * sweep[j] > 0 || (Center(original, i) | Center(original, j)) > 1e-5) return false;
                left = Math.Sign(sweep[i]) * (original[3 * i + 2] - original[3 * j + 2]);
            }
            else
            {
                if (Math.Abs(Normal(original, i) * Direction(original, j)) > angularPrecision || Direction(original, i) * Direction(original, j) > 0) return false;
                left = Normal(original, i) * (reference[j] - reference[i]);
            }
            return Math.Abs(left) * size > Precision.eps;
        }

        /// <summary>+1: the inside of the closed path is on the left side of the curves, -1: on the right side, 0: not closed</summary>
        private int InteriorSide()
        {
            if (!closed) return 0;
            double area = 0.0;
            for (int i = 0; i < count; i++)
            {
                area += startPoint[i].x * endPoint[i].y - startPoint[i].y * endPoint[i].x;
                if (isArc[i]) area += original[3 * i + 2] * original[3 * i + 2] * (sweep[i] - Math.Sin(sweep[i]));
            }
            return Math.Sign(area);
        }

        /// <summary>
        /// Finds the curve opposite to the provided curve: a parallel line or concentric arc on the inner side of the path with no other curve in between.
        /// </summary>
        /// <param name="point">The preferred position on the curve. If there is no opposite curve at this position, the closest position is used</param>
        /// <param name="left">Distance to the opposite curve, see <see cref="TryGetOffset"/></param>
        /// <param name="onCurve">The position on the curve</param>
        /// <param name="onOpposite">The position on the opposite curve</param>
        /// <returns>The index of the opposite curve or -1</returns>
        private int FindOpposite(int i, GeoPoint point, out double left, out GeoPoint2D onCurve, out GeoPoint2D onOpposite)
        {
            left = 0.0;
            onCurve = onOpposite = startPoint[i];
            int found = -1, interior = InteriorSide();
            double bestShift = double.MaxValue;
            // the position on the curve: distance from the start point of a line or (positive) angle from the start of an arc
            double length = isArc[i] ? Math.Abs(sweep[i]) : startPoint[i] | endPoint[i];
            double position = point.IsValid ? PositionOnCurve(i, Normalize(point)) : 0.5 * length;
            if (isArc[i] && position > length) position = position - length < 2 * Math.PI - position ? length : 0.0;
            for (int j = 0; j < count; j++)
            {
                if (!TryGetOffset(i, j, out double offset) || (interior != 0 && Math.Sign(offset) != interior)) continue;
                double from = PositionOnCurve(i, endPoint[j]), to = isArc[i] ? from + Math.Abs(sweep[j]) : PositionOnCurve(i, startPoint[j]);
                if (isArc[i] && from >= length) { from -= 2 * Math.PI; to -= 2 * Math.PI; }
                from = Math.Max(from, 0.0);
                to = Math.Min(to, length);
                if (to - from < 1e-6) continue; // not opposite
                double margin = 0.01 * (to - from);
                double use = Math.Max(from + margin, Math.Min(to - margin, position));
                double shift = position >= from && position <= to ? 0.0 : Math.Abs(use - position) * (isArc[i] ? original[3 * i + 2] : 1.0);
                if (shift > bestShift || (shift == bestShift && Math.Abs(offset) >= Math.Abs(left))) continue;
                GeoPoint2D p1 = PointAtPosition(i, use, 0.0), p2 = PointAtPosition(i, use, offset);
                Line2D connection = new Line2D(p1, p2);
                bool obstructed = false;
                for (int k = 0; k < count && !obstructed; k++)
                {
                    if (k == i || k == j) continue;
                    ICurve2D curve = OriginalCurve2D(k);
                    obstructed = curve.Intersect(connection).Any(ip => curve.IsParameterOnCurve(ip.par1) && ip.par2 > 1e-6 && ip.par2 < 1 - 1e-6);
                }
                if (obstructed) continue;
                found = j;
                bestShift = shift;
                left = offset;
                onCurve = p1;
                onOpposite = p2;
            }
            return found;
        }

        private double PositionOnCurve(int i, GeoPoint2D p)
        {
            if (!isArc[i]) return (p - startPoint[i]) * Direction(original, i);
            GeoVector2D toStart = startPoint[i] - Center(original, i), toPoint = p - Center(original, i);
            double res = PositiveAngle(Math.Sign(sweep[i]) * (Math.Atan2(toPoint.y, toPoint.x) - Math.Atan2(toStart.y, toStart.x)));
            return res > 2 * Math.PI - 1e-9 ? 0.0 : res;
        }

        private GeoPoint2D PointAtPosition(int i, double position, double left)
        {
            if (!isArc[i]) return startPoint[i] + position * Direction(original, i) + left * Normal(original, i);
            GeoVector2D toStart = startPoint[i] - Center(original, i);
            double angle = Math.Atan2(toStart.y, toStart.x) + Math.Sign(sweep[i]) * position;
            return Center(original, i) + (original[3 * i + 2] - Math.Sign(sweep[i]) * left) * new GeoVector2D(Math.Cos(angle), Math.Sin(angle));
        }

        /// <summary>
        /// Finds the band, one side of which contains the provided curve. It extends over all tangentially connected curves, which have an opposite curve in
        /// the same distance. The band may end with half circles. Returns null, if there is no such band or if it only consists of two parallel lines,
        /// in this case use <see cref="ModifyDistance"/>.
        /// </summary>
        /// <param name="index">Index of the curve</param>
        /// <param name="point">The point, where the curve was selected (may be invalid)</param>
        public virtual Band GetBand(int index, GeoPoint point)
        {
            int opposite = FindOpposite(index, point, out double left, out GeoPoint2D onCurve, out GeoPoint2D onOpposite);
            if (opposite < 0) return null;
            List<int> second = GetSegment(index), first = GetSegment(opposite);
            if (second.Intersect(first).Any()) return null;
            Band res = new Band { Width = Math.Abs(left) * size, Side = Math.Sign(left), FirstPoint = ToGlobal(onOpposite), SecondPoint = ToGlobal(onCurve) };
            HashSet<int> used = new HashSet<int>(second.Concat(first));
            int secondStart = second[0], secondEnd = second[second.Count - 1], firstStart = first[0], firstEnd = first[first.Count - 1];
            foreach (bool forward in new[] { true, false })
            {
                int s = forward ? secondEnd : secondStart, f = forward ? firstStart : firstEnd;
                while (true)
                {   // the two sides have opposite directions
                    if (!(forward ? closed || (s < count - 1 && f > 0) : closed || (s > 0 && f < count - 1))) break;
                    if (!(forward ? IsSmooth(s) && IsSmooth(Previous(f)) : IsSmooth(Previous(s)) && IsSmooth(f))) break;
                    int s1 = forward ? Next(s) : Previous(s), f1 = forward ? Previous(f) : Next(f);
                    if (used.Contains(s1) || used.Contains(f1)) break;
                    if (s1 == f1)
                    {
                        if (isArc[s1] && Math.Abs(2 * original[3 * s1 + 2] - Math.Abs(left)) < 1e-5) res.Caps.Add((s1, forward));
                        break;
                    }
                    if (!TryGetOffset(s1, f1, out double offset) || Math.Abs(offset - left) > 1e-5) break;
                    List<int> segment1 = GetSegment(s1), segment2 = GetSegment(f1);
                    if (segment1.Intersect(segment2).Any() || segment1.Concat(segment2).Any(i => used.Contains(i))) break;
                    second.AddRange(segment1);
                    first.AddRange(segment2);
                    used.UnionWith(segment1);
                    used.UnionWith(segment2);
                    s = forward ? segment1[segment1.Count - 1] : segment1[0];
                    f = forward ? segment2[0] : segment2[segment2.Count - 1];
                }
            }
            if (!second.Any(i => isArc[i])) return null;
            res.First = first.ToArray();
            res.Second = second.ToArray();
            if (ModifyBandWidth(res, 1.001 * res.Width, DistanceMode.Symmetric) == null && ModifyBandWidth(res, 0.999 * res.Width, DistanceMode.Symmetric) == null) return null;
            return res;
        }

        /// <summary>
        /// Modifies the width of a band. The bends remain concentric, i.e. the radii of the arcs are modified.
        /// </summary>
        /// <param name="band">The band from <see cref="GetBand"/> of this object</param>
        /// <param name="width">The new width</param>
        /// <param name="mode">Which side moves, <see cref="DistanceMode.Symmetric"/> preserves the center line</param>
        /// <returns>The modified path or null, if not possible</returns>
        public Path ModifyBandWidth(Band band, double width, DistanceMode mode = DistanceMode.Symmetric)
        {
            if (!(width > Precision.eps) || double.IsInfinity(width)) return null;
            double difference = (width - band.Width) / size;
            double moveSecond = difference * (mode == DistanceMode.MoveSecond ? 1.0 : mode == DistanceMode.Symmetric ? 0.5 : 0.0);
            double moveFirst = difference - moveSecond;
            Dictionary<int, double> targets = new Dictionary<int, double>();
            void Offset(int[] curves, double outward)
            {
                foreach (int i in curves)
                {
                    for (int k = 0; k < 3; k++) targets[3 * i + k] = original[3 * i + k];
                    if (isArc[i]) targets[3 * i + 2] += Math.Sign(sweep[i]) * band.Side * outward;
                    else targets[3 * i + 1] -= band.Side * outward;
                }
            }
            Offset(band.First, moveFirst);
            Offset(band.Second, moveSecond);
            foreach ((int arc, bool secondAtStart) in band.Caps)
            {
                GeoVector2D toSecond = (secondAtStart ? startPoint[arc] : endPoint[arc]) - Center(original, arc);
                GeoVector2D move = (0.5 * (moveSecond - moveFirst) / toSecond.Length) * toSecond;
                targets[3 * arc] = original[3 * arc] + move.x;
                targets[3 * arc + 1] = original[3 * arc + 1] + move.y;
                targets[3 * arc + 2] = original[3 * arc + 2] + 0.5 * difference;
            }
            // an arc must not turn inside out
            if (targets.Any(kv => kv.Key % 3 == 2 && isArc[kv.Key / 3] && kv.Value * size < Precision.eps)) return null;
            return Modify(new HashSet<int>(targets.Keys.Select(v => v / 3)), targets);
        }

        /// <summary>
        /// Checks whether the path can be extended or shortened like a telescope at the provided position: the path is cut perpendicular to the
        /// curve through the opposite curve and the two parts are moved apart. If the curve is an arc, one part is rotated
        /// around its center instead. An open path without an opposite curve is only cut at the provided curve.
        /// </summary>
        /// <param name="index">Index of the curve</param>
        /// <param name="point">The point, where the curve was selected (may be invalid)</param>
        /// <returns>The description of the modification or null, if not possible</returns>
        public virtual Telescope GetTelescope(int index, GeoPoint point)
        {
            int opposite = FindOpposite(index, point, out _, out _, out _);
            if (opposite < 0 && closed) return null;
            List<int> after = new List<int>(), before = new List<int>();
            if (opposite < 0)
            {
                after.AddRange(Enumerable.Range(index + 1, count - index - 1));
                before.AddRange(Enumerable.Range(0, index));
            }
            else
            {
                for (int i = Next(index); i != opposite; i = Next(i)) after.Add(i);
                for (int i = Next(opposite); i != index; i = Next(i)) before.Add(i);
                if (after.Count == 0 || before.Count == 0) return null;
            }
            bool secondAtEnd = after.Sum(i => path.Curve(i).Length) <= before.Sum(i => path.Curve(i).Length);
            int[] segment = GetSegment(index).ToArray();
            Telescope res = new Telescope
            {
                Index = index,
                Opposite = opposite,
                IsBend = isArc[index],
                Segment = segment,
                Value = isArc[index] ? segment.Sum(i => Math.Abs(sweep[i])) : segment.Sum(i => path.Curve(i).Length),
                First = (secondAtEnd ? before : after).ToArray(),
                Second = (secondAtEnd ? after : before).ToArray(),
                SecondAtEnd = secondAtEnd
            };
            if (ModifyTelescope(res, 1.001 * res.Value) == null && ModifyTelescope(res, 0.999 * res.Value) == null) return null;
            return res;
        }

        /// <summary>
        /// Extends or shortens the path like a telescope. All curves except the two, which are cut, keep their shape.
        /// </summary>
        /// <param name="telescope">The result of <see cref="GetTelescope"/> of this object</param>
        /// <param name="value">The new value for <see cref="Telescope.Value"/>: a length or an angle in radians</param>
        /// <param name="mode">Which part moves</param>
        /// <returns>The modified path or null, if not possible</returns>
        public virtual Path ModifyTelescope(Telescope telescope, double value, DistanceMode mode = DistanceMode.MoveSecond)
        {
            if (!(value > 0) || double.IsInfinity(value) || (telescope.IsBend && value > 2 * Math.PI - 1e-6)) return null;
            double difference = value - telescope.Value;
            double secondPart = mode == DistanceMode.MoveSecond ? 1.0 : mode == DistanceMode.Symmetric ? 0.5 : 0.0;
            double moveEnd = difference * (telescope.SecondAtEnd ? secondPart : 1.0 - secondPart), moveStart = moveEnd - difference;
            int index = telescope.Index, opposite = telescope.Opposite;
            ModOp Movement(double amount)
            {
                if (telescope.IsBend) return ModOp.Rotate(((Ellipse)path.Curve(index)).Center, plane.Normal, new SweepAngle(Math.Sign(sweep[index]) * amount));
                return ModOp.Translate(amount * path.Curve(index).StartDirection.Normalized);
            }
            ModOp atEnd = Movement(moveEnd), atStart = Movement(moveStart);
            ICurve[] curves = new ICurve[count];
            foreach (int i in telescope.First.Concat(telescope.Second))
            {
                curves[i] = path.Curve(i).Clone();
                bool followsEnd = telescope.SecondAtEnd == telescope.Second.Contains(i);
                ((IGeoObject)curves[i]).Modify(followsEnd ? atEnd : atStart);
            }
            foreach (int i in new[] { index, opposite })
            {
                if (i < 0) continue;
                curves[i] = path.Curve(i).Clone();
                GeoPoint start = (i == index ? atStart : atEnd) * path.Curve(i).StartPoint, end = (i == index ? atEnd : atStart) * path.Curve(i).EndPoint;
                if (curves[i] is Line line)
                {
                    if ((end - start) * path.Curve(i).StartDirection.Normalized < Precision.eps) return null;
                    line.SetTwoPoints(start, end);
                }
                else
                {
                    double newSweep = Math.Abs(sweep[i]) + difference;
                    if (newSweep * original[3 * i + 2] * size < Precision.eps || newSweep > 2 * Math.PI - 1e-6) return null;
                    GeoVector2D toStart = Normalize(start) - Center(original, i);
                    ((Ellipse)curves[i]).SetArcPlaneCenterRadiusAngles(plane, ((Ellipse)path.Curve(i)).Center, original[3 * i + 2] * size,
                        Math.Atan2(toStart.y, toStart.x), Math.Sign(sweep[i]) * newSweep);
                }
            }
            Path result = (Path)path.Clone(); // also clones the attributes
            if (IsNewlySelfIntersecting(curves)) return null;
            result.Set(curves);
            return result;
        }

        /// <summary>A line or an arc in the plane of the path in the normalized coordinate system</summary>
        private ICurve2D NormalizedCurve2D(ICurve curve)
        {
            if (!(curve is Ellipse arc)) return new Line2D(Normalize(curve.StartPoint), Normalize(curve.EndPoint));
            GeoPoint2D center = Normalize(arc.Center);
            GeoVector2D toStart = Normalize(arc.StartPoint) - center;
            return new Arc2D(center, arc.MajorRadius / size, new Angle(Math.Atan2(toStart.y, toStart.x)),
                new SweepAngle(arc.Plane.Normal * plane.Normal > 0 ? arc.SweepParameter : -arc.SweepParameter));
        }
        #endregion

        #region angles
        /// <summary>
        /// The angle between two lines, which are connected by a corner or by a rounding, see <see cref="GetLineAngle(int, GeoPoint)"/>
        /// </summary>
        public class LineAngle
        {
            /// <summary>The line, which is rotated. Contains more than one curve, if the line is divided</summary>
            public int[] Line { get; internal set; }
            /// <summary>true: the pivot is at the end of the line, false: at its start</summary>
            public bool AtEnd { get; internal set; }
            /// <summary>The other line, which is not modified</summary>
            public int Reference { get; internal set; }
            /// <summary>The rounding or cove between the two lines, empty if they meet in a corner</summary>
            public int[] Arc { get; internal set; }
            /// <summary>The common vertex of the two lines or the center of the arc</summary>
            public GeoPoint Pivot { get; internal set; }
            /// <summary>Directions of the two lines, pointing away from the pivot</summary>
            public GeoVector LineDirection { get; internal set; }
            /// <inheritdoc cref="LineDirection"/>
            public GeoVector ReferenceDirection { get; internal set; }
            /// <summary>The angle between the two directions in radians</summary>
            public double Value { get; internal set; }
            internal double Side; // 1.0: the angle is counterclockwise from the reference to the line, -1.0: clockwise
        }

        /// <summary>
        /// The angle between a line and the adjacent line at the end, which is closer to the provided point. If there is no line at this end, the other end is used.
        /// </summary>
        /// <param name="index">Index of the line</param>
        /// <param name="point">Selects the end</param>
        /// <returns>The angle or null, if the curve is not a line or there is no adjacent line</returns>
        public LineAngle GetLineAngle(int index, GeoPoint point)
        {
            if (isArc[index]) return null;
            List<int> segment = GetSegment(index);
            bool atEnd = point.IsValid && (path.Curve(segment[segment.Count - 1]).EndPoint | point) < (path.Curve(segment[0]).StartPoint | point);
            return GetLineAngle(index, atEnd) ?? GetLineAngle(index, !atEnd);
        }

        /// <summary>
        /// The angle between a line and the adjacent line at the specified end
        /// </summary>
        public virtual LineAngle GetLineAngle(int index, bool atEnd)
        {
            if (isArc[index]) return null;
            List<int> segment = GetSegment(index), arcs = new List<int>();
            bool TryGetFollowing(List<int> curves, out int following)
            {
                int last = atEnd ? curves[curves.Count - 1] : curves[0];
                following = atEnd ? Next(last) : Previous(last);
                return (closed || last != (atEnd ? count - 1 : 0)) && !segment.Contains(following);
            }
            if (!TryGetFollowing(segment, out int reference)) return null;
            GeoPoint2D pivot = atEnd ? endPoint[segment[segment.Count - 1]] : startPoint[segment[0]];
            if (isArc[reference])
            {
                if (joints[atEnd ? segment[segment.Count - 1] : reference] == Joint.Connected) return null; // not a rounding
                pivot = Center(original, reference);
                arcs = GetSegment(reference);
                if (!TryGetFollowing(arcs, out reference) || isArc[reference]) return null;
            }
            double sign = atEnd ? 1.0 : -1.0;
            GeoVector2D lineDirection = -sign * Direction(original, segment[0]), referenceDirection = sign * Direction(original, reference);
            double cross = Cross(referenceDirection, lineDirection);
            // parallel lines, connected by an arc: the angle increases, when the line is moved away from the reference
            double side = Math.Abs(cross) > 1e-9 ? cross : Cross(referenceDirection, startPoint[segment[0]] - startPoint[reference]);
            return new LineAngle
            {
                Line = segment.ToArray(),
                AtEnd = atEnd,
                Reference = reference,
                Arc = arcs.ToArray(),
                Pivot = ToGlobal(pivot),
                LineDirection = plane.ToGlobal(lineDirection),
                ReferenceDirection = plane.ToGlobal(referenceDirection),
                Value = Math.Abs(Math.Atan2(cross, referenceDirection * lineDirection)),
                Side = side < 0 ? -1.0 : 1.0
            };
        }

        /// <summary>
        /// Rotates a line around the common vertex with the adjacent line or around the center of the rounding between the two lines. All other lines stay
        /// on their infinite lines, a rounding at the other end of the line keeps its radius. The angle at the other end also changes.
        /// </summary>
        /// <param name="angle">Created by this object, see <see cref="GetLineAngle(int, GeoPoint)"/></param>
        /// <param name="value">The new angle in radians</param>
        /// <returns>The modified path or null, if not possible</returns>
        public virtual Path ModifyLineAngle(LineAngle angle, double value)
        {
            if (!(value > 0 && value < 2 * Math.PI)) return null;
            double delta = angle.Side * (value - angle.Value), sin = Math.Sin(delta), cos = Math.Cos(delta);
            if (Math.Abs(delta) < 1e-12) return (Path)path.Clone();
            GeoPoint2D pivot = Normalize(angle.Pivot);
            GeoPoint2D Rotate(GeoPoint2D p)
            {
                GeoVector2D v = p - pivot;
                return pivot + new GeoVector2D(cos * v.x - sin * v.y, sin * v.x + cos * v.y);
            }
            Dictionary<int, double> targets = new Dictionary<int, double>();
            Dictionary<int, GeoPoint2D> fixedVertices = new Dictionary<int, GeoPoint2D>();
            HashSet<int> line = new HashSet<int>(angle.Line);
            foreach (int i in angle.Line)
            {   // the line keeps its distance to the pivot
                targets[3 * i] = original[3 * i] + delta;
                GeoVector2D normal = new GeoVector2D(-Math.Sin(targets[3 * i]), Math.Cos(targets[3 * i]));
                targets[3 * i + 1] = normal * (pivot - reference[i]) - SignedDistance(original, i, pivot);
                // the vertices of a divided line and free ends are not defined by an intersection
                if (closed ? line.Contains(Previous(i)) : i == 0 || line.Contains(i - 1)) fixedVertices[i] = Rotate(startPoint[i]);
                if (!closed && i == count - 1) fixedVertices[count] = Rotate(endPoint[i]);
            }
            // the line is no longer perpendicular to or aligned with other lines
            List<Condition> valid = conditions.Where(c => !c.Curves.Any(i => line.Contains(i)) || c.Curves.All(i => line.Contains(i)) || c.Curves.Any(i => isArc[i])).ToList();
            HashSet<int> active = new HashSet<int>(line);
            AddDependentArcs(active, valid.Where(c => !c.Curves.Any(i => angle.Arc.Contains(i))).ToList());
            List<int> free = new List<int>();
            foreach (int i in active.Where(i => isArc[i]).OrderBy(i => i))
            {
                free.Add(3 * i);
                free.Add(3 * i + 1);
                // between two parallel lines, which are no longer parallel, the arc would move far away, when its radius is fixed
                if (HasDependentRadius(i)) free.Add(3 * i + 2);
            }
            double[] solution = Solve(targets, free, valid);
            return solution == null ? null : MakePath(solution, fixedVertices);
        }
        #endregion

        #region vertices
        /// <summary>
        /// Moves a vertex to a new position. The tangential and perpendicular connections of the path are preserved, so other vertices may also move:
        /// moving a corner of a rectangle yields a rectangle, where the opposite corner is unchanged. The radii are preserved, if possible.
        /// Vertices without tangential or right-angled curves behave like the vertices of a polyline.
        /// </summary>
        /// <param name="index">The index of the curve, which starts with this vertex, or <see cref="Count"/> for the end point of the last curve</param>
        /// <param name="position">The new position, will be projected into the plane of the path</param>
        /// <returns>The modified path or null, if not possible</returns>
        public virtual Path MoveVertex(int index, GeoPoint position)
        {
            if (index < 0 || index > count || (closed && count == 1)) return null;
            if (closed) index %= count;
            int before = closed ? Previous(index) : index - 1, after = index < count ? index : -1; // -1: free end
            GeoPoint2D from = after >= 0 ? startPoint[after] : endPoint[before], to = Normalize(position), current = from;
            if ((from | to) * size < Precision.eps) return (Path)path.Clone();

            Condition OnCurve(int i, Func<GeoPoint2D> point) => new Condition
            {
                Curves = new[] { i },
                Evaluate = x => isArc[i] ? (point() | Center(x, i)) - x[3 * i + 2] : SignedDistance(x, i, point())
            };
            List<Condition> valid = new List<Condition>(conditions);
            bool isFreeEnd = before < 0 || after < 0;
            HashSet<int> toModify = new HashSet<int>(new[] { before, after }.Where(i => i >= 0));
            // the vertex may slide along the common line or circle of the two curves
            bool sameSupport = !isFreeEnd && joints[before] == Joint.Tangential && isArc[before] == isArc[after] && (!isArc[before] || jointSide[before] == 0);
            if (!isFreeEnd && !sameSupport && joints[before] == Joint.Tangential)
            {   // the two curves only touch each other, so the point of contact must be specified
                double Difference(double[] x, bool horizontal)
                {
                    if (!TryGetVertex(x, before, after, out GeoPoint2D vertex)) return double.NaN;
                    return horizontal ? vertex.x - current.x : vertex.y - current.y;
                }
                valid.Add(new Condition { Curves = new[] { before, after }, Evaluate = x => Difference(x, true) });
                valid.Add(new Condition { Curves = new[] { before, after }, Evaluate = x => Difference(x, false) });
            }
            else
            {
                foreach (int i in sameSupport ? new HashSet<int> { before } : toModify) valid.Add(OnCurve(i, () => current));
            }
            Dictionary<int, GeoPoint2D> fixedVertices = new Dictionary<int, GeoPoint2D> { [index] = to };

            // arcs without any condition may change their radius
            bool IsIndependentArc(int i) => isArc[i] && !valid.Any(c => c.Curves.Length > 1 && c.Curves.Contains(i));
            bool TrySolve(HashSet<int> active, List<Condition> toSolve, bool rotate, bool modifyRadii, out double[] solution)
            {
                List<int> free = new List<int>();
                bool radiusModified = false;
                foreach (int i in active.OrderBy(i => i))
                {
                    if (isArc[i] || rotate) free.Add(3 * i);
                    free.Add(3 * i + 1);
                    if (!modifyRadii || !(HasDependentRadius(i) || IsIndependentArc(i))) continue;
                    free.Add(3 * i + 2);
                    radiusModified = true;
                }
                solution = null;
                if (modifyRadii && !radiusModified) return false; // already tried
                solution = Solve(new Dictionary<int, double>(), free, toSolve, f => current = from + f * (to - from));
                return solution != null;
            }

            if (isFreeEnd || joints[before] == Joint.Connected)
            {   // like a polyline: the other ends of the two curves stay fixed, if there is no other condition
                List<Condition> pinned = new List<Condition>(valid);
                Dictionary<int, GeoPoint2D> pinnedVertices = new Dictionary<int, GeoPoint2D>(fixedVertices);
                foreach (int i in toModify)
                {
                    if (isArc[i] && !IsIndependentArc(i)) continue;
                    foreach (bool atEnd in new[] { false, true })
                    {
                        int vertex = closed ? (atEnd ? Next(i) : i) : (atEnd ? i + 1 : i);
                        bool isEnd = !closed && (vertex == 0 || vertex == count);
                        if (vertex == index || (!isEnd && joints[closed ? Previous(vertex) : vertex - 1] != Joint.Connected)) continue;
                        GeoPoint2D point = atEnd ? endPoint[i] : startPoint[i];
                        pinned.Add(OnCurve(i, () => point));
                        if (isEnd) pinnedVertices[vertex] = point;
                    }
                }
                SetTolerance(pinned);
                HashSet<int> active = new HashSet<int>(toModify);
                AddDependentArcs(active, pinned);
                foreach (bool rotate in new[] { false, true })
                {
                    foreach (bool modifyRadii in new[] { false, true })
                    {
                        if (TrySolve(active, pinned, rotate, modifyRadii, out double[] solution) && MakePath(solution, pinnedVertices) is Path result) return result;
                    }
                }
            }
            SetTolerance(valid);
            foreach (bool rotate in new[] { false, true })
            {   // it is preferred to move more lines instead of rotating a line
                HashSet<int> active = new HashSet<int>(toModify);
                if (rotate)
                {   // first try to keep all other arcs, e.g. the opposite end of a slotted hole
                    for (int i = 0; i < 2; i++)
                    {
                        if (TrySolve(active, valid, true, false, out double[] solution) && MakePath(solution, fixedVertices) is Path result) return result;
                        AddConnectedLines(active, valid);
                    }
                    active = new HashSet<int>(toModify);
                }
                AddDependentArcs(active, valid);
                for (int ring = 0; ring < maxRings; ring++)
                {
                    // moving all curves is not a modification
                    if (!rotate && closed && ring > 0 && active.Count == count) break;
                    foreach (bool modifyRadii in new[] { false, true })
                    {
                        // when there is a solution, which is not a valid path, the position is out of range. Other solutions would be surprising
                        if (TrySolve(active, valid, rotate, modifyRadii, out double[] solution)) return MakePath(solution, fixedVertices);
                    }
                    int activeCount = active.Count;
                    AddConnectedLines(active, valid);
                    AddDependentArcs(active, valid);
                    if (active.Count == activeCount) break;
                }
            }
            return null;
        }

        private void SetTolerance(List<Condition> toSet)
        {
            foreach (Condition condition in toSet) condition.Tolerance = solverPrecision + 2 * Math.Abs(condition.Evaluate(original));
        }
        #endregion

        #region corners
        // These modifications change the number of curves. The curves are trimmed or extended, new curves are inserted or curves are removed.

        internal virtual bool IsCornerJoint(int joint)
        {
            GeoVector2D dir1 = DirectionAt(joint, true), dir2 = DirectionAt(Next(joint), false);
            return Math.Abs(Cross(dir1, dir2)) > 1e-3; // neither a tangential connection nor a cusp
        }

        /// <summary>
        /// All sharp corners of the path. A corner is specified by the index of the curve, which ends there.
        /// </summary>
        public int[] GetCorners() => Enumerable.Range(0, joints.Length).Where(IsCornerJoint).ToArray();

        /// <summary>The position of the corner</summary>
        public GeoPoint GetCornerPoint(int corner) => path.Curve(corner).EndPoint;

        /// <summary>
        /// The sharp corner at one of the two ends of the curve
        /// </summary>
        /// <param name="index">Index of the curve</param>
        /// <param name="point">When there is a corner at both ends, the closer one is returned</param>
        /// <returns>The corner or -1, if there is none</returns>
        public int GetClosestCorner(int index, GeoPoint point)
        {
            List<int> corners = new List<int>();
            if (index < joints.Length) corners.Add(index);
            if (closed || index > 0) corners.Add(Previous(index));
            corners.RemoveAll(i => i >= joints.Length || !IsCornerJoint(i));
            if (corners.Count == 0) return -1;
            return point.IsValid ? corners.OrderBy(i => GetCornerPoint(i) | point).First() : corners[0];
        }

        /// <summary>
        /// Inserts tangential arcs at the corners. A curve between two corners vanishes, when the two arcs exactly meet.
        /// </summary>
        /// <param name="corners">The corners, see <see cref="GetCorners"/></param>
        /// <param name="radius">The radius of all these arcs</param>
        /// <returns>The modified path or null, if the radius is too large</returns>
        public virtual Path RoundCorners(IEnumerable<int> corners, double radius)
        {
            if (!(radius > Precision.eps) || double.IsInfinity(radius)) return null;
            Trimming trimming = new Trimming(this);
            foreach (int i in corners.Distinct())
            {
                int j = Next(i);
                if (!IsCornerJoint(i)) return null;
                Ellipse arc = MakeFillet(i, j, radius, out trimming.End[i], out trimming.Start[j]);
                if (arc == null) return null;
                trimming.Insert(i, arc);
            }
            return trimming.MakePath();
        }

        /// <summary>
        /// Creates the rounding of the corner between the curves i and j or returns null, if not possible. See <see cref="TryGetFillet"/>
        /// </summary>
        private Ellipse MakeFillet(int i, int j, double radius, out double end, out double start)
        {
            if (!TryGetFillet(i, j, radius / size, out GeoPoint2D center, out end, out start)) return null;
            GeoVector2D toStart = PointAtPosition(i, end, 0.0) - center, toEnd = PointAtPosition(j, start, 0.0) - center;
            double side = Math.Sign(Cross(DirectionAt(i, true), DirectionAt(j, false)));
            double startAngle = Math.Atan2(toStart.y, toStart.x);
            Ellipse arc = Ellipse.Construct();
            arc.SetArcPlaneCenterRadiusAngles(plane, ToGlobal(center), radius, startAngle, side * PositiveAngle(side * (Math.Atan2(toEnd.y, toEnd.x) - startAngle)));
            return arc;
        }

        /// <summary>
        /// Replaces the corners by lines.
        /// </summary>
        /// <param name="corners">The corners, see <see cref="GetCorners"/></param>
        /// <param name="distance">The length, by which the curve before the corner is shortened</param>
        /// <param name="secondDistance">The length, by which the curve behind the corner is shortened</param>
        /// <returns>The modified path or null, if the distances are too large</returns>
        public virtual Path ChamferCorners(IEnumerable<int> corners, double distance, double secondDistance)
        {
            if (!(distance > Precision.eps && secondDistance > Precision.eps)) return null;
            Trimming trimming = new Trimming(this);
            foreach (int i in corners.Distinct())
            {
                int j = Next(i);
                if (!IsCornerJoint(i)) return null;
                trimming.End[i] = CurveLength(i) - distance / size / (isArc[i] ? original[3 * i + 2] : 1.0);
                trimming.Start[j] = secondDistance / size / (isArc[j] ? original[3 * j + 2] : 1.0);
                if (trimming.End[i] < 0 || trimming.Start[j] > CurveLength(j)) return null;
                trimming.Insert(i, Line.TwoPoints(ToGlobal(PointAtPosition(i, trimming.End[i], 0.0)), ToGlobal(PointAtPosition(j, trimming.Start[j], 0.0))));
            }
            return trimming.MakePath();
        }

        /// <summary>
        /// Checks whether the curve is a rounding, a cove or a chamfer, which can be removed by extending the two adjacent curves to their intersection point.
        /// </summary>
        /// <param name="index">Index of the curve</param>
        /// <returns>All curves, which have to be removed together: the parts of a divided arc and the opposite arc in the bend of a band. Empty, if not possible</returns>
        public int[] GetRemovableCurves(int index)
        {
            int[] single = GetSegment(index).ToArray();
            if (!IsRemovable(single)) return new int[0];
            if (isArc[index])
            {   // keep the width of a band
                int[] all = single.Union(GetCoupledArcs(single)).ToArray();
                if (RemoveCurves(all) != null) return all;
            }
            return RemoveCurves(single) != null ? single : new int[0];
        }

        /// <summary>
        /// All curves, which are of the same kind as the provided removable curve: arcs with the same radius or chamfers with the same length
        /// </summary>
        /// <param name="index">Index of the curve</param>
        /// <param name="number">The number of the roundings or chamfers, a divided arc only counts once</param>
        /// <returns>The curves to remove, including the opposite arcs of the bends of a band</returns>
        public int[] GetSameRemovableCurves(int index, out int number)
        {
            HashSet<int> res = new HashSet<int>();
            number = 0;
            for (int i = 0; i < count; i++)
            {
                if (isArc[i] != isArc[index] || res.Contains(i)) continue;
                double difference = isArc[i] ? ((Ellipse)path.Curve(i)).MajorRadius - ((Ellipse)path.Curve(index)).MajorRadius : path.Curve(i).Length - path.Curve(index).Length;
                List<int> segment = GetSegment(i);
                if (Math.Abs(difference) > Precision.eps || !IsRemovable(segment)) continue;
                res.UnionWith(segment);
                number++;
            }
            if (isArc[index])
            {   // keep the width of a band
                int[] all = res.Union(GetCoupledArcs(res)).ToArray();
                if (RemoveCurves(all) != null) return all;
            }
            return res.ToArray();
        }

        internal virtual bool IsRemovable(IList<int> segment)
        {
            int first = segment[0], last = segment[segment.Count - 1];
            if (!closed && (first == 0 || last == count - 1)) return false;
            int previous = Previous(first), next = Next(last);
            if (previous == next || segment.Contains(previous)) return false;
            if (isArc[first])
            {
                if (segment.Sum(i => Math.Abs(sweep[i])) > Math.PI - angularPrecision) return false;
                // two arcs connected by two lines are a slotted hole
                List<int> opposite = GetSegment(next);
                if (!isArc[next] && closed)
                {
                    int other = Next(opposite[opposite.Count - 1]);
                    if (isArc[other])
                    {
                        opposite = GetSegment(other);
                        int back = Next(opposite[opposite.Count - 1]);
                        if (GetSegment(back).Contains(previous) && !isArc[previous]) return false;
                    }
                }
            }
            else
            {   // a chamfer bends twice in the same direction, is shorter than the longer one of the adjacent curves and shorter than both, when they are extended
                if (segment.Count > 1 || !IsCornerJoint(previous) || !IsCornerJoint(last)) return false;
                double length = path.Curve(first).Length;
                if (length > 0.99 * Math.Max(path.Curve(previous).Length, path.Curve(next).Length)) return false;
                GeoVector2D dir = Direction(original, first), before = DirectionAt(previous, true), behind = DirectionAt(next, false);
                double cross1 = Cross(before, dir), cross2 = Cross(dir, behind);
                if (cross1 * cross2 <= 0 || before * dir < 0.17 || dir * behind < 0.17) return false; // less than 80°
                if (!TryGetExtension(previous, next, path.Curve(first).PointAt(0.5), out double end, out double start)) return false;
                double extendedPrevious = end * (isArc[previous] ? original[3 * previous + 2] : 1.0) * size;
                double extendedNext = (CurveLength(next) - start) * (isArc[next] ? original[3 * next + 2] : 1.0) * size;
                if (length > 0.99 * Math.Min(extendedPrevious, extendedNext)) return false;
            }
            return TryGetExtension(previous, next, path.Curve(segment[segment.Count / 2]).PointAt(0.5), out _, out _);
        }

        /// <summary>
        /// Removes curves (e.g. roundings) and extends the adjacent curves to their intersection point.
        /// </summary>
        /// <param name="curves">Indices of the curves, see <see cref="GetRemovableCurves"/></param>
        /// <returns>The modified path or null, if not possible</returns>
        public virtual Path RemoveCurves(IEnumerable<int> curves)
        {
            HashSet<int> toRemove = new HashSet<int>(curves);
            if (toRemove.Count == 0 || toRemove.Count >= count) return null;
            Trimming trimming = new Trimming(this);
            trimming.Removed.UnionWith(toRemove);
            foreach (int first in toRemove)
            {
                if (closed || first > 0 ? toRemove.Contains(Previous(first)) : false) continue; // not the first one of consecutive curves
                List<int> consecutive = new List<int> { first };
                while (toRemove.Contains(Next(consecutive[consecutive.Count - 1]))) consecutive.Add(Next(consecutive[consecutive.Count - 1]));
                int last = consecutive[consecutive.Count - 1];
                if (!closed && (first == 0 || last == count - 1 || last < first)) return null;
                int previous = Previous(first), next = Next(last);
                if (previous == next || !TryGetExtension(previous, next, path.Curve(consecutive[consecutive.Count / 2]).PointAt(0.5), out double end, out double start)) return null;
                trimming.End[previous] = end;
                trimming.Start[next] = start;
            }
            return trimming.MakePath();
        }

        private static double Cross(GeoVector2D a, GeoVector2D b) => a.x * b.y - a.y * b.x;

        /// <summary>The length of a line or the (positive) angle of an arc, see <see cref="PointAtPosition"/></summary>
        private double CurveLength(int i) => isArc[i] ? Math.Abs(sweep[i]) : startPoint[i] | endPoint[i];

        /// <summary>
        /// Calculates the circle, which is tangential to both curves at the inner side of their common corner
        /// </summary>
        /// <param name="radius">normalized</param>
        /// <param name="end">The position on curve i, where the arc starts</param>
        /// <param name="start">The position on curve j, where the arc ends</param>
        private bool TryGetFillet(int i, int j, double radius, out GeoPoint2D center, out double end, out double start)
        {
            double left = Math.Sign(Cross(DirectionAt(i, true), DirectionAt(j, false))) * radius;
            center = endPoint[i];
            end = start = 0.0;
            double best = double.MaxValue;
            foreach (GeoPoint2D p in IntersectSupports(i, left, j, left))
            {
                double pi = PositionOnCurve(i, p), pj = PositionOnCurve(j, p);
                double li = CurveLength(i), lj = CurveLength(j);
                if (pi < -1e-9 || pi > li || pj < 0 || pj > lj + 1e-9) continue;
                double trimmed = (li - pi) * (isArc[i] ? original[3 * i + 2] : 1.0) + pj * (isArc[j] ? original[3 * j + 2] : 1.0);
                if (trimmed >= best) continue;
                best = trimmed;
                center = p;
                end = pi;
                start = pj;
            }
            return best < double.MaxValue;
        }

        /// <summary>
        /// Finds the intersection point beyond the end of curve i and before the start of curve j, which is closest to the provided point
        /// </summary>
        private bool TryGetExtension(int i, int j, GeoPoint closeTo, out double end, out double start)
        {
            end = start = 0.0;
            GeoPoint2D reference = Normalize(closeTo);
            double best = double.MaxValue;
            foreach (GeoPoint2D p in IntersectSupports(i, 0.0, j, 0.0))
            {
                double pi = PositionOnCurve(i, p), pj = PositionOnCurve(j, p);
                if (isArc[j]) pj -= 2 * Math.PI;
                if (pi < CurveLength(i) || pj > 0 || (p | reference) >= best) continue;
                if (isArc[j] && CurveLength(j) - pj > 2 * Math.PI - 1e-6) continue;
                best = p | reference;
                end = pi;
                start = pj;
            }
            return best < double.MaxValue;
        }

        /// <summary>
        /// Intersection points of the unbounded curves, which are offset to the left side by the provided distances
        /// </summary>
        private List<GeoPoint2D> IntersectSupports(int i, double leftI, int j, double leftJ)
        {
            List<GeoPoint2D> res = new List<GeoPoint2D>();
            double OffsetRadius(int k, double left) => original[3 * k + 2] - Math.Sign(sweep[k]) * left;
            if (!isArc[i] && !isArc[j])
            {
                GeoVector2D dir = Direction(original, i), normal = Normal(original, j);
                double denominator = dir * normal;
                if (Math.Abs(denominator) < 1e-6) return res;
                GeoPoint2D p = startPoint[i] + leftI * Normal(original, i);
                res.Add(p + ((normal * (startPoint[j] - p) + leftJ) / denominator) * dir);
            }
            else if (isArc[i] && isArc[j])
            {
                double r1 = OffsetRadius(i, leftI), r2 = OffsetRadius(j, leftJ);
                GeoVector2D connection = Center(original, j) - Center(original, i);
                double distance = connection.Length;
                if (r1 < 1e-9 || r2 < 1e-9 || distance < 1e-9) return res;
                double along = (distance * distance + r1 * r1 - r2 * r2) / (2 * distance), square = r1 * r1 - along * along;
                if (square < 0) return res;
                connection = (1.0 / distance) * connection;
                foreach (double sign in new[] { 1.0, -1.0 })
                {
                    res.Add(Center(original, i) + along * connection + (sign * Math.Sqrt(square)) * new GeoVector2D(-connection.y, connection.x));
                }
            }
            else
            {
                int line = isArc[i] ? j : i, arc = isArc[i] ? i : j;
                double left = isArc[i] ? leftJ : leftI, r = OffsetRadius(arc, isArc[i] ? leftI : leftJ);
                double offset = SignedDistance(original, line, Center(original, arc)) - left, square = r * r - offset * offset;
                if (r < 1e-9 || square < 0) return res;
                GeoPoint2D foot = Center(original, arc) - offset * Normal(original, line);
                foreach (double sign in new[] { 1.0, -1.0 }) res.Add(foot + (sign * Math.Sqrt(square)) * Direction(original, line));
            }
            return res;
        }

        /// <summary>
        /// Creates a path from trimmed, removed and inserted curves
        /// </summary>
        private class Trimming
        {
            private readonly ParametricPath owner;
            /// <summary>New start and end positions on the curves, see <see cref="PointAtPosition"/></summary>
            public readonly double[] Start, End;
            public readonly HashSet<int> Removed = new HashSet<int>();
            private readonly Dictionary<int, ICurve> inserted = new Dictionary<int, ICurve>();

            public Trimming(ParametricPath owner)
            {
                this.owner = owner;
                Start = new double[owner.count];
                End = Enumerable.Range(0, owner.count).Select(owner.CurveLength).ToArray();
            }

            /// <summary>Inserts a curve behind the curve with the provided index</summary>
            public void Insert(int index, ICurve curve)
            {
                ((IGeoObject)curve).CopyAttributes((IGeoObject)owner.path.Curve(index));
                inserted[index] = curve;
            }

            /// <summary>Returns null, if the path is not valid</summary>
            public Path MakePath()
            {
                List<ICurve> curves = new List<ICurve>();
                for (int i = 0; i < owner.count; i++)
                {
                    if (!Removed.Contains(i))
                    {
                        ICurve curve = owner.path.Curve(i).Clone();
                        bool startModified = Start[i] != 0.0, endModified = End[i] != owner.CurveLength(i);
                        double length = End[i] - Start[i], scaled = length * owner.size * (owner.isArc[i] ? owner.original[3 * i + 2] : 1.0);
                        bool vanished = false;
                        if (startModified || endModified)
                        {
                            vanished = Math.Abs(scaled) < Precision.eps && startModified && endModified;
                            if (!vanished && scaled < Precision.eps) return null;
                            GeoPoint start = startModified ? owner.ToGlobal(owner.PointAtPosition(i, Start[i], 0.0)) : curve.StartPoint;
                            GeoPoint end = endModified ? owner.ToGlobal(owner.PointAtPosition(i, End[i], 0.0)) : curve.EndPoint;
                            if (curve is Line line) line.SetTwoPoints(start, end);
                            else
                            {
                                if (length > 2 * Math.PI - 1e-6) return null;
                                GeoVector2D toStart = owner.Normalize(start) - Center(owner.original, i);
                                ((Ellipse)curve).SetArcPlaneCenterRadiusAngles(owner.plane, ((Ellipse)curve).Center, ((Ellipse)curve).MajorRadius,
                                    Math.Atan2(toStart.y, toStart.x), Math.Sign(owner.sweep[i]) * length);
                            }
                        }
                        if (!vanished) curves.Add(curve);
                    }
                    if (inserted.TryGetValue(i, out ICurve toInsert)) curves.Add(toInsert);
                }
                if (curves.Count == 0 || owner.IsNewlySelfIntersecting(curves)) return null;
                Path result = (Path)owner.path.Clone(); // also clones the attributes
                result.Set(curves.ToArray());
                return result.IsClosed == owner.closed ? result : null;
            }
        }

        /// <summary>Is the path of these curves self intersecting, while the original path is not?</summary>
        private bool IsNewlySelfIntersecting(IEnumerable<ICurve> curves)
        {
            return IsSelfIntersecting(curves.Select(NormalizedCurve2D).ToArray(), null)
                && !IsSelfIntersecting(Enumerable.Range(0, count).Select(OriginalCurve2D).ToArray(), null);
        }
        #endregion

        #region conditions
        private int Next(int i) => (i + 1) % count;

        private void AddJoint(int i)
        {
            int j = Next(i);
            GeoVector2D dir1 = DirectionAt(i, true), dir2 = DirectionAt(j, false);
            double cross = dir1.x * dir2.y - dir1.y * dir2.x;
            double dot = dir1 * dir2;
            if (Math.Abs(cross) < angularPrecision) joints[i] = Joint.Tangential;
            else if (Math.Abs(dot) < angularPrecision) joints[i] = Joint.Perpendicular;
            else joints[i] = Joint.Connected;

            GeoPoint2D vertex = endPoint[i];
            if (!isArc[i] && !isArc[j])
            {
                if (joints[i] == Joint.Tangential) AddAligned(i, j);
                else if (joints[i] == Joint.Perpendicular) AddFixedAngle(i, j);
            }
            else if (isArc[i] && isArc[j])
            {
                GeoPoint2D c1 = Center(original, i), c2 = Center(original, j);
                GeoVector2D connection = c2 - c1;
                double r1 = original[3 * i + 2], r2 = original[3 * j + 2];
                if (joints[i] == Joint.Tangential)
                {
                    if (connection.Length < 1e-6 && Math.Abs(r1 - r2) < 1e-6)
                    {   // two parts of the same circle
                        for (int k = 0; k < 3; k++)
                        {
                            int k1 = 3 * i + k, k2 = 3 * j + k;
                            conditions.Add(new Condition { Curves = new[] { i, j }, Evaluate = x => x[k1] - x[k2] });
                        }
                        jointSide[i] = 0; // the vertex has a fixed angle on the circle
                    }
                    else
                    {   // the two centers and the vertex are collinear
                        double s1 = Math.Sign((vertex - c1) * connection), s2 = Math.Sign((vertex - c2) * connection);
                        conditions.Add(new Condition
                        {
                            Curves = new[] { i, j },
                            Evaluate = x => (Center(x, j) - Center(x, i)).Length - s1 * x[3 * i + 2] + s2 * x[3 * j + 2]
                        });
                        jointSide[i] = s1;
                    }
                }
                else
                {
                    if (joints[i] == Joint.Perpendicular)
                    {
                        conditions.Add(new Condition
                        {
                            Curves = new[] { i, j },
                            Evaluate = x => (Center(x, j) - Center(x, i)).Length - Math.Sqrt(x[3 * i + 2] * x[3 * i + 2] + x[3 * j + 2] * x[3 * j + 2])
                        });
                    }
                    jointSide[i] = Math.Sign(connection.x * (vertex.y - c1.y) - connection.y * (vertex.x - c1.x));
                }
            }
            else
            {
                int line = isArc[i] ? j : i, arc = isArc[i] ? i : j;
                double side = Math.Sign(SignedDistance(original, line, Center(original, arc)));
                if (joints[i] == Joint.Tangential)
                {
                    conditions.Add(new Condition { Curves = new[] { i, j }, Evaluate = x => SignedDistance(x, line, Center(x, arc)) - side * x[3 * arc + 2] });
                }
                else if (joints[i] == Joint.Perpendicular)
                {
                    conditions.Add(new Condition { Curves = new[] { i, j }, Evaluate = x => SignedDistance(x, line, Center(x, arc)) });
                }
                jointSide[i] = Math.Sign((vertex - Center(original, arc)) * Direction(original, line));
            }
        }

        /// <summary>The direction of the curve at its end or start point</summary>
        private GeoVector2D DirectionAt(int i, bool atEnd)
        {
            if (!isArc[i]) return Direction(original, i);
            GeoVector2D radial = (atEnd ? endPoint[i] : startPoint[i]) - Center(original, i);
            double f = Math.Sign(sweep[i]) / radial.Length;
            return new GeoVector2D(-f * radial.y, f * radial.x);
        }

        /// <summary>
        /// A rounding or cove between two perpendicular lines: the lines must stay perpendicular
        /// </summary>
        private void AddRightAnglesAcrossArcs()
        {
            for (int i = 0; i < count; i++)
            {
                if (!isArc[i] || !TryGetNeighbours(i, out int previous, out int next)) continue;
                if (isArc[previous] || isArc[next] || previous == next) continue;
                if (Math.Abs(Direction(original, previous) * Direction(original, next)) < angularPrecision) AddFixedAngle(previous, next);
            }
        }

        private bool TryGetNeighbours(int i, out int previous, out int next)
        {
            previous = (i + count - 1) % count;
            next = Next(i);
            return count > 1 && (closed || (i > 0 && i < count - 1));
        }

        /// <summary>The angle between the two lines is a multiple of 90°</summary>
        private void AddFixedAngle(int i, int j, bool alignment = false)
        {
            double angle = Math.Round((original[3 * j] - original[3 * i]) / (Math.PI / 2)) * (Math.PI / 2);
            conditions.Add(new Condition { Curves = new[] { i, j }, Alignment = alignment, Evaluate = x => x[3 * j] - x[3 * i] - angle });
        }

        private void AddAligned(int i, int j)
        {
            AddFixedAngle(i, j, true);
            conditions.Add(new Condition { Curves = new[] { i, j }, Alignment = true, Evaluate = x => SignedDistance(x, i, PointOnLine(x, j)) });
        }

        private void AddAlignments()
        {
            double precision = Math.Max(Precision.eps / size, 1e-6);
            for (int i = 0; i < count; i++)
            {
                if (isArc[i]) continue;
                GeoVector2D normal = Normal(original, i);
                for (int j = i + 1; j < count; j++)
                {
                    if (isArc[j] || Math.Abs(normal * (startPoint[j] - reference[i])) >= precision || Math.Abs(normal * (endPoint[j] - reference[i])) >= precision) continue;
                    if (Math.Abs(normal * Direction(original, j)) < angularPrecision && !GetAlignedLines(i).Contains(j)) AddAligned(i, j);
                }
            }
        }
        #endregion

        #region solver
        /// <summary>
        /// Finds a solution with as few modified curves as possible.
        /// </summary>
        /// <param name="toModify">The curves, which are explicitly modified</param>
        /// <param name="targets">The new values for parameters of these curves. Their other parameters are free</param>
        private Path Modify(HashSet<int> toModify, Dictionary<int, double> targets)
        {
            // when aligned lines are explicitly moved to different positions, they are no longer aligned
            List<Condition> valid = conditions.Where(c => !(c.Alignment && c.Curves.All(i => toModify.Contains(i)))).ToList();
            HashSet<int> active = new HashSet<int>(toModify);
            AddDependentArcs(active, valid);
            for (int ring = 0; ring < maxRings; ring++)
            {
                // the radius of an arc between two parallel tangential lines is defined by the distance of these lines
                List<int> dependentRadii = active.Where(i => HasDependentRadius(i) && !targets.ContainsKey(3 * i + 2)).ToList();
                for (int attempt = 0; attempt < (dependentRadii.Count > 0 ? 3 : 2); attempt++)
                {   // first keep the directions of the lines, then allow rotated lines, then also modified radii
                    List<int> free = new List<int>();
                    foreach (int i in active.OrderBy(i => i))
                    {
                        if (isArc[i] || attempt > 0) free.Add(3 * i);
                        free.Add(3 * i + 1);
                        if (attempt == 2 && dependentRadii.Contains(i)) free.Add(3 * i + 2);
                    }
                    free.RemoveAll(v => targets.ContainsKey(v));
                    double[] solution = Solve(targets, free, valid);
                    if (solution == null) continue;
                    Path result = MakePath(solution);
                    if (result != null) return result;
                }
                int before = active.Count;
                if (ring % 2 == 0) AddConnectedLines(active, valid);
                else AddDependentArcs(active, valid);
                if (active.Count == before)
                {
                    if (ring % 2 == 0) AddDependentArcs(active, valid);
                    else AddConnectedLines(active, valid);
                    if (active.Count == before) return null; // everything is released
                }
            }
            return null;
        }

        private bool HasDependentRadius(int i)
        {
            return isArc[i] && TryGetNeighbours(i, out int previous, out int next) && !isArc[previous] && !isArc[next]
                && joints[previous] == Joint.Tangential && joints[i] == Joint.Tangential
                && Math.Abs(Normal(original, previous) * Direction(original, next)) < angularPrecision;
        }

        /// <summary>
        /// Adds the lines, which are aligned with active lines, and the arcs, which have a tangential or perpendicular connection to active curves
        /// </summary>
        private void AddDependentArcs(HashSet<int> active, List<Condition> valid)
        {
            Expand(active, valid, (condition, i) => condition.Alignment || isArc[i], true);
        }

        /// <summary>Adds the lines, which have a common condition with the active curves</summary>
        private void AddConnectedLines(HashSet<int> active, List<Condition> valid)
        {
            Expand(active, valid, (condition, i) => !isArc[i], false);
            Expand(active, valid, (condition, i) => condition.Alignment, true);
        }

        private static void Expand(HashSet<int> active, List<Condition> valid, Func<Condition, int, bool> accept, bool repeat)
        {
            bool added;
            do
            {
                List<int> toAdd = new List<int>();
                foreach (Condition condition in valid)
                {
                    if (!condition.Curves.Any(i => active.Contains(i))) continue;
                    toAdd.AddRange(condition.Curves.Where(i => !active.Contains(i) && accept(condition, i)));
                }
                added = toAdd.Count > 0;
                active.UnionWith(toAdd);
            } while (added && repeat);
        }

        /// <summary>
        /// Changes the parameters from the original values to the target values in several steps. This makes sure that we get
        /// the solution, which evolves from the original path, when there is more than one solution.
        /// </summary>
        /// <param name="setProgress">Called with values up to 1 before each step, when the conditions depend on the progress</param>
        private double[] Solve(Dictionary<int, double> targets, List<int> free, List<Condition> valid, Action<double> setProgress = null)
        {
            double[] x = (double[])original.Clone();
            HashSet<int> freeCurves = new HashSet<int>(free.Select(v => v / 3));
            Condition[] toSolve = valid.Where(c => c.Curves.Any(i => freeCurves.Contains(i))).ToArray();
            for (int step = 1; step <= homotopySteps; step++)
            {
                double f = (double)step / homotopySteps;
                setProgress?.Invoke(f);
                foreach (KeyValuePair<int, double> kv in targets) x[kv.Key] = step == homotopySteps ? kv.Value : original[kv.Key] + f * (kv.Value - original[kv.Key]);
                if (!Newton(x, free, toSolve)) return null;
            }
            // also check the conditions between fixed curves
            foreach (Condition condition in valid) if (!(Math.Abs(condition.Evaluate(x)) <= condition.Tolerance)) return null;
            return x;
        }

        /// <summary>
        /// Gauss-Newton iteration with the smallest possible step. There may be redundant conditions (e.g. the last right angle
        /// of a rectangle) as well as undetermined parameters, hence the pseudo inverse.
        /// </summary>
        private bool Newton(double[] x, List<int> free, Condition[] toSolve)
        {
            if (toSolve.Length == 0 || free.Count == 0) return true;
            // it is preferred to move a line instead of rotating it
            double[] weight = free.Select(v => v % 3 == 0 && !isArc[v / 3] ? 0.1 : 1.0).ToArray();
            const double h = 1e-6;
            for (int iteration = 0; iteration < 25; iteration++)
            {
                Vector<double> residual = Vector<double>.Build.Dense(toSolve.Length, i => toSolve[i].Evaluate(x));
                double error = residual.AbsoluteMaximum();
                if (double.IsNaN(error) || double.IsInfinity(error)) return false;
                if (error < 1e-15) return true;
                Matrix<double> jacobian = Matrix<double>.Build.Dense(toSolve.Length, free.Count);
                for (int j = 0; j < free.Count; j++)
                {
                    int v = free[j];
                    double saved = x[v];
                    for (int i = 0; i < toSolve.Length; i++)
                    {
                        if (!toSolve[i].Curves.Contains(v / 3)) continue;
                        x[v] = saved + h;
                        double plus = toSolve[i].Evaluate(x);
                        x[v] = saved - h;
                        double minus = toSolve[i].Evaluate(x);
                        jacobian[i, j] = weight[j] * (plus - minus) / (2 * h);
                    }
                    x[v] = saved;
                }
                var svd = jacobian.Svd(true);
                Vector<double> rotated = svd.U.TransposeThisAndMultiply(residual);
                Vector<double> scaled = Vector<double>.Build.Dense(free.Count);
                double minSingular = 1e-8 * svd.S[0];
                for (int i = 0; i < svd.S.Count; i++) if (svd.S[i] > minSingular) scaled[i] = -rotated[i] / svd.S[i];
                Vector<double> delta = svd.VT.TransposeThisAndMultiply(scaled);
                double change = 0.0;
                for (int j = 0; j < free.Count; j++)
                {
                    x[free[j]] += weight[j] * delta[j];
                    change = Math.Max(change, Math.Abs(weight[j] * delta[j]));
                }
                if (change < 1e-14) break;
            }
            return toSolve.All(c => Math.Abs(c.Evaluate(x)) <= c.Tolerance);
        }
        #endregion

        #region result
        /// <summary>
        /// Creates the path from the parameters. Returns null, if the path is not valid.
        /// </summary>
        /// <param name="x">The parameters of the curves</param>
        /// <param name="fixedVertices">Specified positions of vertices, the key is the index of the curve, which starts with this vertex</param>
        private Path MakePath(double[] x, Dictionary<int, GeoPoint2D> fixedVertices = null)
        {
            bool IsFixed(int vertexIndex, out GeoPoint2D position)
            {
                position = GeoPoint2D.Origin;
                return fixedVertices != null && fixedVertices.TryGetValue(vertexIndex, out position);
            }
            bool[] changed = new bool[count];
            for (int i = 0; i < count; i++)
            {
                for (int k = 0; k < 3; k++) changed[i] |= Math.Abs(x[3 * i + k] - original[3 * i + k]) > 1e-13;
                if (isArc[i] && x[3 * i + 2] * size < Precision.eps) return null;
            }
            GeoPoint2D[] start = (GeoPoint2D[])startPoint.Clone(), end = (GeoPoint2D[])endPoint.Clone();
            bool[] startChanged = new bool[count], endChanged = new bool[count];
            for (int i = 0; i < joints.Length; i++)
            {
                int j = Next(i);
                bool isFixed = IsFixed(j, out GeoPoint2D fixedVertex);
                if (!changed[i] && !changed[j] && !isFixed) continue;
                if (!TryGetVertex(x, i, j, out GeoPoint2D vertex)) return null;
                if (isFixed)
                {   // on a common line or circle the vertex is not defined by the two curves, otherwise it must be the correct intersection point
                    bool sameSupport = joints[i] == Joint.Tangential && isArc[i] == isArc[j] && (!isArc[i] || jointSide[i] == 0);
                    if (!sameSupport && (vertex | fixedVertex) > 1e-6) return null;
                    vertex = fixedVertex;
                }
                end[i] = start[j] = vertex;
                endChanged[i] = startChanged[j] = true;
            }
            if (joints.Length < count)
            {   // the free ends of an open path
                if (IsFixed(0, out GeoPoint2D fixedStart) || changed[0])
                {
                    start[0] = IsFixed(0, out fixedStart) ? fixedStart : FreeEnd(x, 0, startPoint[0]);
                    startChanged[0] = true;
                }
                if (IsFixed(count, out GeoPoint2D fixedEnd) || changed[count - 1])
                {
                    end[count - 1] = IsFixed(count, out fixedEnd) ? fixedEnd : FreeEnd(x, count - 1, endPoint[count - 1]);
                    endChanged[count - 1] = true;
                }
            }
            ICurve[] curves = new ICurve[count];
            ICurve2D[] curves2d = new ICurve2D[count];
            for (int i = 0; i < count; i++)
            {
                bool modified = changed[i] || startChanged[i] || endChanged[i];
                curves[i] = path.Curve(i).Clone();
                if (!isArc[i])
                {
                    if (modified)
                    {   // the line must not vanish or reverse its direction
                        if ((end[i] - start[i]) * Direction(x, i) * size < Precision.eps) return null;
                        ((Line)curves[i]).SetTwoPoints(startChanged[i] ? ToGlobal(start[i]) : path.Curve(i).StartPoint,
                            endChanged[i] ? ToGlobal(end[i]) : path.Curve(i).EndPoint);
                    }
                    curves2d[i] = new Line2D(start[i], end[i]);
                }
                else
                {
                    GeoPoint2D center = Center(x, i);
                    double radius = x[3 * i + 2];
                    GeoVector2D toStart = start[i] - center, toEnd = end[i] - center;
                    double startAngle = Math.Atan2(toStart.y, toStart.x);
                    double newSweep = sweep[i];
                    if (modified && !(closed && count == 1))
                    {
                        newSweep = PositiveAngle(Math.Sign(sweep[i]) * (Math.Atan2(toEnd.y, toEnd.x) - startAngle));
                        if (newSweep * radius * size < Precision.eps) return null;
                        // an arc which vanishes and reappears on the other side turns into (almost) a full circle and vice versa
                        if (Math.Abs(newSweep - Math.Abs(sweep[i])) > Math.PI) return null;
                        newSweep *= Math.Sign(sweep[i]);
                    }
                    if (modified) ((Ellipse)curves[i]).SetArcPlaneCenterRadiusAngles(plane, ToGlobal(center), radius * size, startAngle, newSweep);
                    curves2d[i] = new Arc2D(center, radius, new Angle(startAngle), new SweepAngle(newSweep));
                }
            }
            bool[] toCheck = Enumerable.Range(0, count).Select(i => changed[i] || startChanged[i] || endChanged[i]).ToArray();
            if (IsSelfIntersecting(curves2d, toCheck) && !IsSelfIntersecting(Enumerable.Range(0, count).Select(OriginalCurve2D).ToArray(), toCheck)) return null;
            Path result = (Path)path.Clone(); // also clones the attributes
            result.Set(curves);
            return result;
        }

        private ICurve2D OriginalCurve2D(int i)
        {
            if (!isArc[i]) return new Line2D(startPoint[i], endPoint[i]);
            GeoVector2D toStart = startPoint[i] - Center(original, i);
            return new Arc2D(Center(original, i), original[3 * i + 2], new Angle(Math.Atan2(toStart.y, toStart.x)), new SweepAngle(sweep[i]));
        }

        private bool TryGetVertex(double[] x, int i, int j, out GeoPoint2D vertex)
        {
            vertex = endPoint[i];
            if (!isArc[i] && !isArc[j])
            {
                if (joints[i] == Joint.Tangential)
                {   // parts of the same line
                    vertex = Foot(x, i, vertex);
                    return true;
                }
                GeoVector2D dir1 = Direction(x, i);
                double denominator = dir1 * Normal(x, j);
                if (Math.Abs(denominator) < 1e-9) return false; // the lines have become parallel
                GeoPoint2D onLine = PointOnLine(x, i);
                vertex = onLine - (SignedDistance(x, j, onLine) / denominator) * dir1;
                return true;
            }
            if (isArc[i] && isArc[j])
            {
                GeoPoint2D c1 = Center(x, i);
                GeoVector2D connection = Center(x, j) - c1;
                double r1 = x[3 * i + 2], r2 = x[3 * j + 2], distance = connection.Length;
                if (joints[i] == Joint.Tangential)
                {
                    if (jointSide[i] == 0) vertex = OnCircle(x, i, vertex);
                    else if (distance < 1e-12) return false;
                    else vertex = c1 + (jointSide[i] * r1 / distance) * connection;
                    return true;
                }
                if (distance < 1e-12) return false;
                connection = (1.0 / distance) * connection;
                double along = (distance * distance + r1 * r1 - r2 * r2) / (2 * distance);
                double square = r1 * r1 - along * along;
                if (square < 0) return false;
                vertex = c1 + along * connection + (jointSide[i] * Math.Sqrt(square)) * new GeoVector2D(-connection.y, connection.x);
                return true;
            }
            int line = isArc[i] ? j : i, arc = isArc[i] ? i : j;
            vertex = Foot(x, line, Center(x, arc));
            if (joints[i] != Joint.Tangential)
            {
                double radius = x[3 * arc + 2], offset = SignedDistance(x, line, Center(x, arc));
                double square = radius * radius - offset * offset;
                if (square < 0) return false;
                vertex = vertex + (jointSide[i] * Math.Sqrt(square)) * Direction(x, line);
            }
            return true;
        }

        private GeoPoint2D FreeEnd(double[] x, int i, GeoPoint2D point) => isArc[i] ? OnCircle(x, i, point) : Foot(x, i, point);

        /// <summary>The point on the modified circle at the same angle as the provided point on the original circle</summary>
        private GeoPoint2D OnCircle(double[] x, int i, GeoPoint2D point)
        {
            GeoVector2D radial = point - Center(original, i);
            return Center(x, i) + (x[3 * i + 2] / radial.Length) * radial;
        }

        /// <param name="toCheck">Only check intersections with these curves, null: check all</param>
        private bool IsSelfIntersecting(ICurve2D[] curves, bool[] toCheck)
        {
            int numberOfJoints = curves.Length > 1 ? (closed ? curves.Length : curves.Length - 1) : 0; // the number of curves may differ from the original path
            BoundingRect[] extents = curves.Select(c => c.GetExtent()).ToArray();
            for (int i = 0; i < curves.Length; i++)
            {
                for (int j = i + 1; j < curves.Length; j++)
                {
                    if ((toCheck == null || toCheck[i] || toCheck[j]) && !BoundingRect.Disjoint(extents[i], extents[j]))
                    {
                        foreach (GeoPoint2DWithParameter ip in curves[i].Intersect(curves[j]))
                        {
                            if (!curves[i].IsParameterOnCurve(ip.par1) || !curves[j].IsParameterOnCurve(ip.par2)) continue;
                            // not the common vertex. Intersections close to a tangential connection are not very precise
                            if (i < numberOfJoints && (i + 1) % curves.Length == j && (ip.p | curves[i].EndPoint) < 1e-3) continue;
                            if (j < numberOfJoints && (j + 1) % curves.Length == i && (ip.p | curves[j].EndPoint) < 1e-3) continue;
                            return true;
                        }
                    }
                }
            }
            return false;
        }
        #endregion

        #region 2d geometry in normalized coordinates
        private GeoPoint2D Normalize(GeoPoint p) => GeoPoint2D.Origin + (1.0 / size) * (plane.Project(p) - origin);
        private GeoPoint ToGlobal(GeoPoint2D p) => plane.ToGlobal(origin + size * (p - GeoPoint2D.Origin));
        private static GeoPoint2D Center(double[] x, int i) => new GeoPoint2D(x[3 * i], x[3 * i + 1]);
        private static GeoVector2D Direction(double[] x, int i) => new GeoVector2D(Math.Cos(x[3 * i]), Math.Sin(x[3 * i]));
        private static GeoVector2D Normal(double[] x, int i) => new GeoVector2D(-Math.Sin(x[3 * i]), Math.Cos(x[3 * i]));
        private GeoPoint2D PointOnLine(double[] x, int i) => reference[i] + x[3 * i + 1] * Normal(x, i);
        /// <summary>Distance of the point from the line, positive on the left side</summary>
        private double SignedDistance(double[] x, int line, GeoPoint2D p) => Normal(x, line) * (p - reference[line]) - x[3 * line + 1];
        private GeoPoint2D Foot(double[] x, int line, GeoPoint2D p) => p - SignedDistance(x, line, p) * Normal(x, line);
        private static double PositiveAngle(double a)
        {
            a %= 2 * Math.PI;
            return a < 0 ? a + 2 * Math.PI : a;
        }
        #endregion
    }
}
