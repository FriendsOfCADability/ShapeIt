using CADability.Curve2D;
using CADability.GeoObject;
using MathNet.Numerics.LinearAlgebra;
using System;
using System.Collections.Generic;
using System.Linq;

namespace CADability
{
    /// <summary>
    /// Modifies distances and radii of a planar <see cref="Path"/>, which consists of lines and circular arcs. This is for paths what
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
    /// The original path is never changed. All modifying methods refer to the original path and return a new path, or null, if the
    /// modification is not possible. To combine modifications, create a new ParametricPath from the result.
    /// </summary>
    public class ParametricPath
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
            foreach (Condition condition in conditions) condition.Tolerance = solverPrecision + 2 * Math.Abs(condition.Evaluate(original));
        }

        /// <summary>
        /// Creates a ParametricPath for the provided path. Returns null, if this kind of path is not supported: it must be planar
        /// and may only contain lines, circular arcs and polylines. Polylines (and other composed curves) are decomposed into their lines, in this
        /// case <see cref="Path"/> is a flattened clone of the provided path. All indices refer to <see cref="Path"/>.
        /// </summary>
        /// <param name="path">The path to modify, it will not be changed</param>
        /// <returns>The ParametricPath or null</returns>
        public static ParametricPath Create(Path path)
        {
            if (path == null || path.CurveCount == 0 || path.GetPlanarState() != PlanarState.Planar) return null;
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
            return new ParametricPath(path);
        }

        #region properties of the original path
        /// <summary>
        /// The original path. This is the path provided to <see cref="Create(Path)"/> or a flattened clone of it. Must not be modified.
        /// </summary>
        public Path Path => path;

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
            return TryGetDistance2D(first, second, arcDistance, out double distance, out _) ? distance : double.NaN;
        }

        /// <summary>
        /// Returns the distance of two parallel lines or of two arcs and the (normalized) direction from the first to the second curve.
        /// </summary>
        /// <returns>false, if there is no such distance</returns>
        public bool TryGetDistance(int first, int second, ArcDistance arcDistance, out double distance, out GeoVector direction)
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
        /// Finds the curve, which is closest to the intersection point of the provided beam (e.g. the mouse position) with the plane of the path.
        /// </summary>
        /// <param name="beam">The beam</param>
        /// <param name="point">The point on the curve</param>
        /// <returns>The index of the curve or -1, if the beam is parallel to the plane</returns>
        public int GetClosestCurve(Axis beam, out GeoPoint point)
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
        public bool IsCorner(int index)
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
            return Enumerable.Range(0, count).Where(i => isArc[i] && Math.Abs(original[3 * i + 2] - original[3 * index + 2]) * size < Precision.eps).ToArray();
        }

        /// <summary>
        /// Returns the distances, which the user might want to modify when he selects the curve with the provided index. For a line these are the distance
        /// of the two parallel lines, which it connects (its length without the roundings), and the distances to parallel lines, the closest first.
        /// For arcs, which are not corners, and for the lines between such arcs, it is the distance of the arcs. Only distances are
        /// returned, which can actually be modified.
        /// </summary>
        public List<DistanceProposal> GetDistanceProposals(int index)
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
            double radius = original[3 * arcs[0] + 2] * size;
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
        public Path ModifyDistance(int first, int second, double distance, DistanceMode mode = DistanceMode.MoveSecond,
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
        public Path MoveCurves(Dictionary<int, GeoVector> toMove)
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
        /// Modifies the radius of one or more arcs.
        /// </summary>
        /// <param name="arcs">Indices of the arcs</param>
        /// <param name="radius">The new radius for all these arcs</param>
        /// <param name="keepCenter">true: the centers stay fixed and the connected curves are adapted (e.g. the end of a slotted hole),
        /// false: the connected curves stay on their infinite lines or circles and the centers move (e.g. the rounding of a corner)</param>
        /// <returns>The modified path or null, if not possible</returns>
        public Path ModifyRadius(IEnumerable<int> arcs, double radius, bool keepCenter)
        {
            HashSet<int> toModify = new HashSet<int>(arcs);
            if (toModify.Count == 0 || toModify.Any(i => !isArc[i]) || !(radius > Precision.eps) || double.IsInfinity(radius)) return null;
            Dictionary<int, double> targets = new Dictionary<int, double>();
            foreach (int i in toModify)
            {
                targets[3 * i + 2] = radius / size;
                if (keepCenter)
                {
                    targets[3 * i] = original[3 * i];
                    targets[3 * i + 1] = original[3 * i + 1];
                }
            }
            return Modify(toModify, targets);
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
        private double[] Solve(Dictionary<int, double> targets, List<int> free, List<Condition> valid)
        {
            double[] x = (double[])original.Clone();
            HashSet<int> freeCurves = new HashSet<int>(free.Select(v => v / 3));
            Condition[] toSolve = valid.Where(c => c.Curves.Any(i => freeCurves.Contains(i))).ToArray();
            for (int step = 1; step <= homotopySteps; step++)
            {
                double f = (double)step / homotopySteps;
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
        private Path MakePath(double[] x)
        {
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
                if (!changed[i] && !changed[j]) continue;
                if (!TryGetVertex(x, i, j, out GeoPoint2D vertex)) return null;
                end[i] = start[j] = vertex;
                endChanged[i] = startChanged[j] = true;
            }
            if (joints.Length < count)
            {   // the free ends of an open path
                if (changed[0])
                {
                    start[0] = FreeEnd(x, 0, startPoint[0]);
                    startChanged[0] = true;
                }
                if (changed[count - 1])
                {
                    end[count - 1] = FreeEnd(x, count - 1, endPoint[count - 1]);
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
                    if (modified && joints.Length > 0)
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

        private bool IsSelfIntersecting(ICurve2D[] curves, bool[] toCheck)
        {
            BoundingRect[] extents = curves.Select(c => c.GetExtent()).ToArray();
            for (int i = 0; i < curves.Length; i++)
            {
                for (int j = i + 1; j < curves.Length; j++)
                {
                    if ((toCheck[i] || toCheck[j]) && !BoundingRect.Disjoint(extents[i], extents[j]))
                    {
                        foreach (GeoPoint2DWithParameter ip in curves[i].Intersect(curves[j]))
                        {
                            if (!curves[i].IsParameterOnCurve(ip.par1) || !curves[j].IsParameterOnCurve(ip.par2)) continue;
                            // not the common vertex. Intersections close to a tangential connection are not very precise
                            if (i < joints.Length && Next(i) == j && (ip.p | curves[i].EndPoint) < 1e-3) continue;
                            if (j < joints.Length && Next(j) == i && (ip.p | curves[j].EndPoint) < 1e-3) continue;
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
