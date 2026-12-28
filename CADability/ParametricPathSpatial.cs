using CADability.GeoObject;
using System;
using System.Collections.Generic;
using System.Linq;

namespace CADability
{
    public partial class ParametricPath
    {
        /// <summary>
        /// The implementation for paths, which are not planar. There is no common plane, but two connected lines always define a plane. So the path is
        /// treated as a polyline, where the corners may be rounded: roundings are not curves of their own but properties of the corners. They
        /// are recalculated from the modified corners. All other arcs (coves, half circles, arcs at the ends) are rigid: they may only be moved.
        /// <para>
        /// Lines keep their directions, when distances or radii are modified: a line, which is moved, slides along the adjacent lines, as far as this is possible,
        /// and takes the adjacent lines with it in the remaining direction.
        /// </para>
        /// </summary>
        private sealed class Spatial : ParametricPath
        {
            /// <summary>A vertex of the polyline</summary>
            private class Node
            {
                public GeoPoint Position; // the intersection point of the two lines, when there is a rounding
                public double Radius; // of the rounding, 0.0: no rounding
                public GeoPoint Center; // of the rounding
                public int[] Arcs = new int[0]; // the rounding, may be divided
            }
            /// <summary>A line or a rigid arc between two nodes</summary>
            private class Edge
            {
                public int[] Curves; // a single line or the parts of an arc
                public bool IsArc;
                public GeoVector Direction; // normalized, lines only
                public GeoVector StartRadial, EndRadial; // normalized, arcs only: from the center to the start- and end point
                public bool IsHalfCircle;
            }
            /// <summary>The modified nodes and edges</summary>
            private class State
            {
                public GeoPoint[] Nodes;
                public double[] Radii; // of the nodes
                public ModOp[] Movement; // of the rigid arcs
                public double[] RadiusChange; // of the rigid arcs
                public Dictionary<int, ICurve> Replaced = new Dictionary<int, ICurve>();
            }

            private readonly List<Node> nodes = new List<Node>();
            private readonly List<Edge> edges = new List<Edge>(); // edges[i] starts at nodes[i]
            private readonly int[] edgeOf, nodeOf; // for each curve: the edge or the node, to which it belongs, or -1
            private readonly double extent;

            public Spatial(Path path) : base(path, true)
            {
                extent = path.Vertices.Max(p => p | path.StartPoint);
                edgeOf = Enumerable.Repeat(-1, count).ToArray();
                nodeOf = Enumerable.Repeat(-1, count).ToArray();
                int first = 0;
                if (closed) while (isArc[first] && (IsContinued(Previous(first)) || IsRounding(GetSegment(first)))) first++;
                int[] rounding = new int[0]; // in front of the next edge
                for (int k = 0; k < count;)
                {
                    int i = (first + k) % count;
                    int[] segment = isArc[i] ? GetSegment(i).ToArray() : new[] { i };
                    k += segment.Length;
                    if (isArc[i] && IsRounding(segment))
                    {
                        rounding = segment;
                        continue;
                    }
                    nodes.Add(MakeNode(path.Curve(i).StartPoint, rounding));
                    rounding = new int[0];
                    Edge edge = new Edge { Curves = segment, IsArc = isArc[i] };
                    if (isArc[i])
                    {
                        Ellipse arc = (Ellipse)path.Curve(i);
                        edge.StartRadial = (arc.StartPoint - arc.Center).Normalized;
                        edge.EndRadial = (path.Curve(segment[segment.Length - 1]).EndPoint - arc.Center).Normalized;
                        edge.IsHalfCircle = Math.Abs(segment.Sum(j => sweep[j]) - Math.PI) < 1e-3;
                    }
                    else edge.Direction = path.Curve(i).StartDirection.Normalized;
                    foreach (int j in segment) edgeOf[j] = edges.Count;
                    edges.Add(edge);
                }
                if (!closed) nodes.Add(MakeNode(path.EndPoint, rounding));
                else if (rounding.Length > 0) nodes[0] = MakeNode(nodes[0].Position, rounding);
                for (int k = 0; k < nodes.Count; k++) foreach (int i in nodes[k].Arcs) nodeOf[i] = k;
            }

            private Node MakeNode(GeoPoint position, int[] arcs)
            {
                if (arcs.Length == 0) return new Node { Position = position };
                Ellipse arc = (Ellipse)path.Curve(arcs[0]);
                double angle = arcs.Sum(i => sweep[i]);
                return new Node
                {
                    Position = arc.StartPoint + arc.MajorRadius * Math.Tan(angle / 2) * arc.StartDirection.Normalized,
                    Radius = arc.MajorRadius,
                    Center = arc.Center,
                    Arcs = arcs
                };
            }

            private bool IsRounding(IList<int> segment)
            {
                int first = segment[0], last = segment[segment.Count - 1];
                if (!closed && (first == 0 || last == count - 1)) return false;
                int previous = Previous(first), next = Next(last);
                if (previous == next || isArc[previous] || isArc[next]) return false;
                // the lines at the ends of (almost) half a circle have no intersection point
                return IsSmooth(previous) && IsSmooth(last) && segment.Sum(i => sweep[i]) < Math.PI - 0.01;
            }

            #region topology
            private int NodeBehind(int edge) => (edge + 1) % nodes.Count;
            private int EdgeBefore(int node) => node > 0 ? node - 1 : closed ? edges.Count - 1 : -1;
            private int EdgeBehind(int node) => node < edges.Count ? node : -1;
            private int Neighbour(int edge, bool forward) => forward ? EdgeBehind(NodeBehind(edge)) : EdgeBefore(edge);
            private int NodeAt(int edge, bool atEnd) => atEnd ? NodeBehind(edge) : edge;

            private static bool IsParallel(GeoVector dir1, GeoVector dir2) => (dir1 ^ dir2).Length < angularPrecision;
            private static GeoVector PerpendicularPart(GeoVector v, GeoVector dir) => v - (v * dir) * dir;

            /// <summary>Is this node only a division of a line?</summary>
            private bool IsDivision(int node)
            {
                int before = EdgeBefore(node), behind = EdgeBehind(node);
                return before >= 0 && behind >= 0 && !edges[before].IsArc && !edges[behind].IsArc && nodes[node].Radius == 0.0
                    && IsParallel(edges[before].Direction, edges[behind].Direction) && edges[before].Direction * edges[behind].Direction > 0;
            }

            /// <summary>The last edge of the divided line in this direction</summary>
            private int LastPart(int edge, bool forward)
            {
                for (int k = 0; k < edges.Count && IsDivision(NodeAt(edge, forward)); k++) edge = Neighbour(edge, forward);
                return edge;
            }

            internal override bool IsSmooth(int i)
            {
                return i < joints.Length && joints[i] == Joint.Tangential && path.Curve(i).EndDirection * path.Curve(Next(i)).StartDirection > 0;
            }

            internal override bool IsContinued(int i)
            {
                int j = Next(i);
                if (i == j || !IsSmooth(i) || isArc[i] != isArc[j]) return false;
                if (!isArc[i]) return true;
                Ellipse arc1 = (Ellipse)path.Curve(i), arc2 = (Ellipse)path.Curve(j);
                double precision = 1e-6 * arc1.MajorRadius;
                return (arc1.Center | arc2.Center) < precision && Math.Abs(arc1.MajorRadius - arc2.MajorRadius) < precision && IsParallel(arc1.Plane.Normal, arc2.Plane.Normal);
            }

            /// <summary>
            /// A few consecutive curves as a path of its own. Returns null, if they don't have a common plane.
            /// </summary>
            private ParametricPath GetPlanarPart(IEnumerable<int> curves)
            {
                Path part = Path.Construct();
                part.Set(curves.Select(i => path.Curve(i).Clone()).ToArray());
                ParametricPath res = Create(part);
                return res is Spatial ? null : res;
            }
            #endregion

            #region calculation of the modified path
            private State Unchanged()
            {
                return new State
                {
                    Nodes = nodes.Select(n => n.Position).ToArray(),
                    Radii = nodes.Select(n => n.Radius).ToArray(),
                    Movement = Enumerable.Repeat(ModOp.Identity, edges.Count).ToArray(),
                    RadiusChange = new double[edges.Count]
                };
            }

            /// <summary>
            /// Moves edges and all other edges, which have to follow because the directions of the lines are preserved.
            /// </summary>
            /// <param name="toMove">The movement of the edges, a null vector fixes the edge. For lines only the part perpendicular to the line is relevant</param>
            /// <param name="radiusChange">The change of the radius of some rigid arcs, which are contained in <paramref name="toMove"/></param>
            /// <param name="adaptHalfCircles">Half circles between two parallel lines may change their radius</param>
            /// <param name="released">Lines, which may change their direction</param>
            /// <returns>The modified nodes and arcs or null, if not possible</returns>
            private State MoveEdges(Dictionary<int, GeoVector> toMove, Dictionary<int, double> radiusChange = null, bool adaptHalfCircles = false, HashSet<int> released = null)
            {
                State res = Unchanged();
                GeoVector[] atStart = new GeoVector[edges.Count], atEnd = new GeoVector[edges.Count]; // the same for lines: the perpendicular part
                GeoVector[] shift = new GeoVector[edges.Count];
                for (int i = 0; i < edges.Count; i++) atStart[i] = atEnd[i] = shift[i] = GeoVector.NullVector;
                foreach (KeyValuePair<int, GeoVector> kv in toMove)
                {
                    Edge edge = edges[kv.Key];
                    if (edge.IsArc)
                    {
                        shift[kv.Key] = kv.Value;
                        if (radiusChange != null && radiusChange.TryGetValue(kv.Key, out double change)) res.RadiusChange[kv.Key] = change;
                        atStart[kv.Key] = kv.Value + res.RadiusChange[kv.Key] * edge.StartRadial;
                        atEnd[kv.Key] = kv.Value + res.RadiusChange[kv.Key] * edge.EndRadial;
                    }
                    else atStart[kv.Key] = atEnd[kv.Key] = PerpendicularPart(kv.Value, edge.Direction);
                }
                double largest = Math.Max(1e-12 * extent, toMove.Keys.Max(i => Math.Max(atStart[i].Length, atEnd[i].Length)));
                bool IsNull(GeoVector v) => v.Length < 1e-9 * largest;
                foreach (int from in toMove.Keys)
                {
                    foreach (bool forward in new[] { true, false })
                    {
                        GeoVector move = forward ? atEnd[from] : atStart[from];
                        int previous = from;
                        for (int i = Neighbour(from, forward); i >= 0 && !IsNull(move); i = Neighbour(i, forward))
                        {
                            if (toMove.ContainsKey(i) || (released != null && released.Contains(i))) break;
                            Edge edge = edges[i];
                            if (edge.IsArc)
                            {
                                GeoVector near = move, far = move, center = move;
                                if (adaptHalfCircles && edge.IsHalfCircle)
                                {
                                    GeoVector radial = forward ? edge.StartRadial : edge.EndRadial;
                                    double diameterChange = move * radial;
                                    res.RadiusChange[i] += diameterChange / 2;
                                    center = move - (diameterChange / 2) * radial;
                                    far = move - diameterChange * radial;
                                }
                                shift[i] += center;
                                atStart[i] += forward ? near : far;
                                atEnd[i] += forward ? far : near;
                                move = far;
                            }
                            else
                            {   // the common vertex of two lines slides along the second line, so this part of the movement isn't propagated
                                GeoVector normal = edges[previous].IsArc ? GeoVector.NullVector : edges[previous].Direction ^ edge.Direction;
                                if (normal.Length < angularPrecision) move = PerpendicularPart(move, edge.Direction);
                                else
                                {
                                    normal.Norm();
                                    move = (move * normal) * normal;
                                }
                                atStart[i] += move;
                                atEnd[i] += move;
                            }
                            previous = i;
                        }
                    }
                }
                double tolerance = 1e-3 * angularPrecision * extent + 10 * angularPrecision * largest;
                for (int k = 0; k < nodes.Count; k++)
                {
                    int before = EdgeBefore(k), behind = EdgeBehind(k);
                    bool useBefore = before >= 0 && (released == null || !released.Contains(before)), useBehind = behind >= 0 && (released == null || !released.Contains(behind));
                    if (!useBefore && !useBehind) continue;
                    GeoVector move1 = useBefore ? atEnd[before] : GeoVector.NullVector, move2 = useBehind ? atStart[behind] : GeoVector.NullVector, move;
                    if (!useBehind) move = move1;
                    else if (!useBefore) move = move2;
                    else
                    {
                        Edge edge1 = edges[before], edge2 = edges[behind];
                        GeoVector difference = move1 - move2; // must be a combination of the directions of the lines
                        if (edge1.IsArc && edge2.IsArc)
                        {
                            if (difference.Length > tolerance) return null;
                            move = move1;
                        }
                        else if (edge1.IsArc || edge2.IsArc)
                        {
                            if (PerpendicularPart(difference, edge1.IsArc ? edge2.Direction : edge1.Direction).Length > tolerance) return null;
                            move = edge1.IsArc ? move1 : move2;
                        }
                        else
                        {
                            GeoVector normal = edge1.Direction ^ edge2.Direction;
                            if (normal.Length < angularPrecision)
                            {
                                if (difference.Length > tolerance) return null;
                                move = move1;
                            }
                            else
                            {
                                if (Math.Abs(difference * normal.Normalized) > tolerance) return null;
                                move = move1 - (((difference ^ edge2.Direction) * normal) / (normal * normal)) * edge1.Direction;
                            }
                        }
                    }
                    res.Nodes[k] = nodes[k].Position + move;
                }
                for (int i = 0; i < edges.Count; i++) if (edges[i].IsArc) res.Movement[i] = ModOp.Translate(shift[i]);
                return res;
            }

            /// <summary>
            /// Creates the path from the modified nodes. Returns null, if the path is not valid.
            /// </summary>
            private Path MakePath(State state)
            {
                AdjustDivisions(state);
                double precision = 1e-11 * extent;
                bool IsSame(GeoPoint p1, GeoPoint p2) => (p1 | p2) < precision;
                GeoVector[] direction = new GeoVector[edges.Count];
                for (int i = 0; i < edges.Count; i++)
                {
                    if (edges[i].IsArc) continue;
                    direction[i] = state.Nodes[NodeBehind(i)] - state.Nodes[i];
                    if (direction[i].Length < Precision.eps) return null;
                    direction[i].Norm();
                    // the line has been shortened by more than its length
                    if (direction[i] * edges[i].Direction < 0 && IsParallel(direction[i], edges[i].Direction)) return null;
                }
                double[] trim = new double[nodes.Count], angle = new double[nodes.Count];
                for (int k = 0; k < nodes.Count; k++)
                {
                    if (nodes[k].Arcs.Length == 0) continue;
                    GeoVector dir1 = direction[EdgeBefore(k)], dir2 = direction[EdgeBehind(k)];
                    angle[k] = Math.Atan2((dir1 ^ dir2).Length, dir1 * dir2);
                    if (angle[k] < angularPrecision || angle[k] > Math.PI - angularPrecision || state.Radii[k] < Precision.eps) return null;
                    trim[k] = state.Radii[k] * Math.Tan(angle[k] / 2);
                }
                ICurve[] curves = new ICurve[count];
                for (int i = 0; i < edges.Count; i++)
                {
                    int behind = NodeBehind(i);
                    if (!edges[i].IsArc)
                    {
                        Line line = (Line)path.Curve(edges[i].Curves[0]).Clone();
                        GeoPoint start = state.Nodes[i] + trim[i] * direction[i], end = state.Nodes[behind] - trim[behind] * direction[i];
                        if ((end - start) * direction[i] < Precision.eps) return null; // no space for the roundings
                        line.SetTwoPoints(IsSame(start, line.StartPoint) ? line.StartPoint : start, IsSame(end, line.EndPoint) ? line.EndPoint : end);
                        curves[edges[i].Curves[0]] = line;
                        continue;
                    }
                    foreach (int j in edges[i].Curves)
                    {
                        if (state.Replaced.TryGetValue(j, out curves[j])) continue;
                        Ellipse arc = (Ellipse)path.Curve(j).Clone();
                        if (!state.Movement[i].IsIdentity(1e-13)) arc.Modify(state.Movement[i]);
                        if (state.RadiusChange[i] != 0.0)
                        {
                            if (arc.MajorRadius + state.RadiusChange[i] < Precision.eps) return null;
                            arc.SetArcPlaneCenterRadiusAngles(arc.Plane, arc.Center, arc.MajorRadius + state.RadiusChange[i], arc.StartParameter, arc.SweepParameter);
                        }
                        curves[j] = arc;
                    }
                    if ((curves[edges[i].Curves[0]].StartPoint | state.Nodes[i]) > 1e-7 * extent
                        || (curves[edges[i].Curves[edges[i].Curves.Length - 1]].EndPoint | state.Nodes[behind]) > 1e-7 * extent) return null; // the arc would have to be deformed
                }
                for (int k = 0; k < nodes.Count; k++)
                {
                    int[] arcs = nodes[k].Arcs;
                    if (arcs.Length == 0) continue;
                    GeoVector dir1 = direction[EdgeBefore(k)], toCenter = PerpendicularPart(direction[EdgeBehind(k)], dir1).Normalized;
                    GeoPoint start = state.Nodes[k] - trim[k] * dir1, end = state.Nodes[k] + trim[k] * direction[EdgeBehind(k)];
                    bool unchanged = state.Radii[k] == nodes[k].Radius && IsSame(start, path.Curve(arcs[0]).StartPoint) && IsSame(end, path.Curve(arcs[arcs.Length - 1]).EndPoint);
                    GeoPoint center = start + state.Radii[k] * toCenter;
                    double from = 0.0, originalAngle = arcs.Sum(i => sweep[i]);
                    foreach (int i in arcs)
                    {
                        Ellipse arc = (Ellipse)path.Curve(i).Clone();
                        double part = angle[k] * sweep[i] / originalAngle;
                        if (!unchanged) arc.SetArcPlaneCenterRadiusAngles(new Plane(center, -toCenter, dir1), center, state.Radii[k], from, part);
                        from += part;
                        curves[i] = arc;
                    }
                }
                for (int i = 0; i < joints.Length; i++)
                {   // lines, which change their direction, may lose the connection to rigid arcs. Right angles of lines may change
                    if (joints[i] == Joint.Connected) continue;
                    int j = Next(i);
                    if (joints[i] == Joint.Perpendicular && !isArc[i] && !isArc[j]) continue;
                    GeoVector dir1 = curves[i].EndDirection.Normalized, dir2 = curves[j].StartDirection.Normalized;
                    if (joints[i] == Joint.Perpendicular ? Math.Abs(dir1 * dir2) > 2 * angularPrecision
                        : (dir1 ^ dir2).Length > 2 * angularPrecision || (dir1 * dir2 > 0) != (path.Curve(i).EndDirection * path.Curve(j).StartDirection > 0)) return null;
                }
                Path result = (Path)path.Clone(); // also clones the attributes
                result.Set(curves);
                return result.IsClosed == closed ? result : null;
            }

            /// <summary>
            /// When a divided line has changed its direction, the points of division must follow
            /// </summary>
            private void AdjustDivisions(State state)
            {
                for (int i = 0; i < edges.Count; i++)
                {
                    if (edges[i].IsArc || IsDivision(i) || !IsDivision(NodeBehind(i))) continue; // not the first part of a divided line
                    List<int> divisions = new List<int>();
                    int end = NodeBehind(i);
                    while (IsDivision(end) && end != i)
                    {
                        divisions.Add(end);
                        end = NodeBehind(end);
                    }
                    GeoPoint newStart = state.Nodes[i], newEnd = state.Nodes[end];
                    if ((newStart | newEnd) < Precision.eps) return;
                    GeoVector dir = (newEnd - newStart).Normalized;
                    if (divisions.All(k => PerpendicularPart(state.Nodes[k] - newStart, dir).Length < 1e-9 * extent)) continue;
                    double length = nodes[i].Position | nodes[end].Position;
                    foreach (int k in divisions) state.Nodes[k] = newStart + ((nodes[i].Position | nodes[k].Position) / length) * (newEnd - newStart);
                }
            }
            #endregion

            #region properties and distances
            public override bool IsPlanar => false;

            public override GeoVector GetNormal(int first, int second = -1)
            {
                if (path.Curve(first) is Ellipse arc) return arc.Plane.Normal;
                GeoVector dir = path.Curve(first).StartDirection.Normalized;
                if (second >= 0)
                {
                    GeoVector normal = dir ^ (path.Curve(second).StartPoint - path.Curve(first).StartPoint);
                    if (normal.Length > Precision.eps) return normal.Normalized;
                }
                foreach (bool forward in new[] { true, false })
                {
                    int edge = Neighbour(LastPart(edgeOf[first], forward), forward);
                    if (edge < 0) continue;
                    if (edges[edge].IsArc) return ((Ellipse)path.Curve(edges[edge].Curves[0])).Plane.Normal;
                    GeoVector normal = dir ^ edges[edge].Direction;
                    if (normal.Length > angularPrecision) return normal.Normalized;
                }
                return new Plane(path.StartPoint, dir).DirectionX;
            }

            public override bool TryGetDistance(int first, int second, ArcDistance arcDistance, out double distance, out GeoVector direction)
            {
                distance = double.NaN;
                direction = GeoVector.NullVector;
                if (first == second || isArc[first] != isArc[second]) return false;
                if (isArc[first])
                {   // roundings are defined by the lines. The outermost points are not defined, because the arcs may have different planes
                    if (arcDistance != ArcDistance.Centers || edgeOf[first] < 0 || edgeOf[second] < 0) return false;
                    direction = ((Ellipse)path.Curve(second)).Center - ((Ellipse)path.Curve(first)).Center;
                }
                else
                {
                    GeoVector dir = edges[edgeOf[first]].Direction;
                    if (!IsParallel(dir, edges[edgeOf[second]].Direction)) return false;
                    direction = PerpendicularPart(path.Curve(second).PointAt(0.5) - path.Curve(first).PointAt(0.5), dir);
                }
                if (direction.Length < Math.Max(Precision.eps, 1e-6 * extent)) return false;
                distance = direction.Length;
                direction.Norm();
                return true;
            }

            public override int GetClosestCurve(Axis beam, out GeoPoint point)
            {
                GeoVector dir = beam.Direction.Normalized;
                return FindClosestCurve(p => PerpendicularPart(p - beam.Location, dir).Length, (start, lineDir) =>
                {   // the square of the distance is a quadratic function of the position on the line
                    GeoVector v = PerpendicularPart(start - beam.Location, dir), d = PerpendicularPart(lineDir, dir);
                    return d * d < 1e-12 * (lineDir * lineDir) ? 0.5 : -(v * d) / (d * d);
                }, out point);
            }

            public override int GetClosestCurve(GeoPoint point)
            {
                return FindClosestCurve(p => p | point, (start, lineDir) => ((point - start) * lineDir) / (lineDir * lineDir), out _);
            }

            private int FindClosestCurve(Func<GeoPoint, double> distance, Func<GeoPoint, GeoVector, double> positionOnLine, out GeoPoint point)
            {
                const int samples = 32;
                int found = -1;
                double minDistance = double.MaxValue;
                point = GeoPoint.Invalid;
                for (int i = 0; i < count; i++)
                {
                    ICurve curve = path.Curve(i);
                    double position;
                    if (!isArc[i]) position = Math.Max(0.0, Math.Min(1.0, positionOnLine(curve.StartPoint, curve.EndPoint - curve.StartPoint)));
                    else
                    {
                        position = Enumerable.Range(0, samples + 1).Select(k => (double)k / samples).OrderBy(u => distance(curve.PointAt(u))).First();
                        double from = Math.Max(0.0, position - 1.0 / samples), to = Math.Min(1.0, position + 1.0 / samples);
                        for (int k = 0; k < 40; k++)
                        {
                            double u1 = from + (to - from) / 3, u2 = to - (to - from) / 3;
                            if (distance(curve.PointAt(u1)) < distance(curve.PointAt(u2))) to = u2;
                            else from = u1;
                        }
                        position = (from + to) / 2;
                    }
                    GeoPoint p = curve.PointAt(position);
                    if (distance(p) >= minDistance) continue;
                    minDistance = distance(p);
                    found = i;
                    point = p;
                }
                return found;
            }

            public override bool IsCorner(int index)
            {
                if (!isArc[index]) return false;
                if (nodeOf[index] >= 0) return true;
                int before = Neighbour(edgeOf[index], false), behind = Neighbour(edgeOf[index], true);
                return before >= 0 && behind >= 0 && !edges[before].IsArc && !edges[behind].IsArc && !IsParallel(edges[before].Direction, edges[behind].Direction);
            }

            public override List<DistanceProposal> GetDistanceProposals(int index)
            {
                List<DistanceProposal> res = new List<DistanceProposal>();
                if (isArc[index])
                {
                    if (IsCorner(index)) return res;
                    for (int i = 0; i < count; i++)
                    {
                        if (i != index && isArc[i] && !IsCorner(i) && edgeOf[i] != edgeOf[index]) AddProposal(res, i, index, ArcDistance.Centers, DistanceMode.MoveSecond);
                    }
                    return res;
                }
                int ConnectedEdge(bool forward) => Neighbour(LastPart(edgeOf[index], forward), forward);
                int previous = ConnectedEdge(false), next = ConnectedEdge(true);
                if (previous >= 0 && next >= 0 && previous != next && edges[previous].IsArc == edges[next].IsArc)
                {
                    AddProposal(res, edges[previous].Curves[0], edges[next].Curves[0], ArcDistance.Centers, edges[previous].IsArc ? DistanceMode.MoveSecond : DistanceMode.Symmetric);
                }
                List<int> handled = new List<int>();
                foreach (int i in Enumerable.Range(0, count).Where(i => !isArc[i] && !double.IsNaN(GetDistance(i, index)))
                    .OrderBy(i => Math.Round(GetDistance(i, index) / Precision.eps)).ThenBy(i => path.Curve(i).PointAt(0.5) | path.Curve(index).PointAt(0.5)))
                {
                    if (handled.Any(j => GetSegment(j).Contains(i))) continue;
                    handled.Add(i);
                    AddProposal(res, i, index, ArcDistance.Centers, DistanceMode.MoveSecond);
                }
                return res;
            }

            public override Path ModifyDistance(int first, int second, double distance, DistanceMode mode = DistanceMode.MoveSecond,
                ArcDistance arcDistance = ArcDistance.Centers, IEnumerable<int> moreFirst = null, IEnumerable<int> moreSecond = null)
            {
                if (!(distance > 0) || double.IsInfinity(distance)) return null;
                if (!TryGetDistance(first, second, arcDistance, out double currentDistance, out GeoVector direction)) return null;
                double difference = distance - currentDistance;
                double secondPart = mode == DistanceMode.MoveSecond ? 1.0 : mode == DistanceMode.Symmetric ? 0.5 : 0.0;
                GeoVector moveFirst = (-(1.0 - secondPart) * difference) * direction;
                GeoVector moveSecond = (secondPart * difference) * direction;
                Dictionary<int, GeoVector> toMove = new Dictionary<int, GeoVector>();
                if (moreFirst != null) foreach (int i in moreFirst) toMove[i] = moveFirst;
                if (moreSecond != null) foreach (int i in moreSecond) toMove[i] = moveSecond;
                toMove[first] = moveFirst;
                toMove[second] = moveSecond;
                return MoveCurves(toMove);
            }

            public override Path MoveCurves(Dictionary<int, GeoVector> toMove)
            {
                Dictionary<int, GeoVector> edgesToMove = new Dictionary<int, GeoVector>();
                foreach (KeyValuePair<int, GeoVector> kv in toMove)
                {
                    if (edgeOf[kv.Key] >= 0) edgesToMove[edgeOf[kv.Key]] = kv.Value; // roundings follow the lines
                }
                if (edgesToMove.Count == 0) return null;
                foreach (bool adaptHalfCircles in new[] { false, true })
                {
                    if (adaptHalfCircles && !edges.Any(e => e.IsHalfCircle)) break;
                    State state = MoveEdges(edgesToMove, null, adaptHalfCircles);
                    if (state != null) return MakePath(state);
                }
                return null;
            }

            public override Path ModifyRadius(IEnumerable<int> arcs, double radius, bool keepCenter)
            {
                HashSet<int> toModify = new HashSet<int>(arcs);
                if (toModify.Count == 0 || toModify.Any(i => !isArc[i]) || !(radius > Precision.eps) || double.IsInfinity(radius)) return null;
                HashSet<int> roundings = new HashSet<int>(toModify.Where(i => nodeOf[i] >= 0).Select(i => nodeOf[i]));
                HashSet<int> rigidArcs = new HashSet<int>(toModify.Where(i => edgeOf[i] >= 0).Select(i => edgeOf[i]));
                State state;
                if (keepCenter)
                {
                    Dictionary<int, GeoVector> toMove = new Dictionary<int, GeoVector>();
                    Dictionary<int, double> radiusChange = new Dictionary<int, double>();
                    foreach (int k in roundings)
                    {
                        double change = radius - nodes[k].Radius;
                        foreach (bool atEnd in new[] { false, true })
                        {
                            GeoPoint contact = atEnd ? path.Curve(nodes[k].Arcs[nodes[k].Arcs.Length - 1]).EndPoint : path.Curve(nodes[k].Arcs[0]).StartPoint;
                            int line = atEnd ? EdgeBehind(k) : EdgeBefore(k);
                            GeoVector move = change * (contact - nodes[k].Center).Normalized;
                            // a line between two arcs must be moved by both arcs in the same way
                            if (toMove.TryGetValue(line, out GeoVector other) && (other - move).Length > 10 * angularPrecision * Math.Abs(change)) return null;
                            toMove[line] = move;
                        }
                    }
                    foreach (int i in rigidArcs)
                    {
                        toMove[i] = GeoVector.NullVector;
                        radiusChange[i] = radius - ((Ellipse)path.Curve(edges[i].Curves[0])).MajorRadius;
                    }
                    state = MoveEdges(toMove, radiusChange);
                    if (state == null) return null;
                }
                else
                {
                    state = Unchanged();
                    foreach (int i in rigidArcs)
                    {   // the lines stay on their infinite lines, e.g. a cove
                        int before = Neighbour(i, false), behind = Neighbour(i, true);
                        if (before < 0 || behind < 0 || before == behind || edges[before].IsArc || edges[behind].IsArc) return null;
                        List<int> curves = new List<int> { edges[before].Curves[0] };
                        curves.AddRange(edges[i].Curves);
                        curves.Add(edges[behind].Curves[0]);
                        Path part = GetPlanarPart(curves)?.ModifyRadius(Enumerable.Range(1, curves.Count - 2), radius, false);
                        if (part == null || PerpendicularPart(part.Curve(0).EndPoint - nodes[i].Position, edges[before].Direction).Length > 1e-7 * extent
                            || PerpendicularPart(part.Curve(curves.Count - 1).StartPoint - nodes[NodeBehind(i)].Position, edges[behind].Direction).Length > 1e-7 * extent) return null;
                        for (int k = 1; k < curves.Count - 1; k++) state.Replaced[curves[k]] = part.Curve(k).Clone();
                        state.Nodes[i] = part.Curve(0).EndPoint;
                        state.Nodes[NodeBehind(i)] = part.Curve(curves.Count - 1).StartPoint;
                    }
                }
                foreach (int k in roundings) state.Radii[k] = radius;
                return MakePath(state);
            }

            public override int[] GetCoupledArcs(IEnumerable<int> arcs)
            {
                HashSet<int> given = new HashSet<int>(arcs);
                return given.SelectMany(i => GetSegment(i)).Distinct().Where(i => !given.Contains(i)).ToArray();
            }
            #endregion

            #region bands
            /// <summary>The two sides of a band have a constant distance only in a plane</summary>
            public override Band GetBand(int index, GeoPoint point) => null;

            public override Telescope GetTelescope(int index, GeoPoint point)
            {
                if (closed && isArc[index]) return null;
                List<int> after = new List<int>(), before = new List<int>();
                bool[] nodesAtEnd = null;
                if (!closed)
                {
                    after.AddRange(Enumerable.Range(index + 1, count - index - 1));
                    before.AddRange(Enumerable.Range(0, index));
                }
                else
                {   // the plane perpendicular to the line at the selected point divides the vertices into two parts
                    Line line = (Line)path.Curve(index);
                    GeoVector dir = edges[edgeOf[index]].Direction;
                    double position = point.IsValid ? Math.Max(0.001, Math.Min(0.999, line.PositionOf(point))) : 0.5;
                    GeoPoint cut = line.PointAt(position);
                    nodesAtEnd = nodes.Select(n => (n.Position - cut) * dir > 0).ToArray();
                    for (int i = 0; i < count; i++)
                    {
                        if (nodeOf[i] >= 0) (nodesAtEnd[nodeOf[i]] ? after : before).Add(i);
                        else
                        {
                            bool startMoves = nodesAtEnd[edgeOf[i]], endMoves = nodesAtEnd[NodeBehind(edgeOf[i])];
                            if (startMoves == endMoves) (startMoves ? after : before).Add(i);
                        }
                    }
                }
                bool secondAtEnd = after.Sum(i => path.Curve(i).Length) <= before.Sum(i => path.Curve(i).Length);
                int[] segment = GetSegment(index).ToArray();
                Telescope res = new Telescope
                {
                    Index = index,
                    Opposite = -1,
                    IsBend = isArc[index],
                    Segment = segment,
                    Value = isArc[index] ? segment.Sum(i => sweep[i]) : segment.Sum(i => path.Curve(i).Length),
                    First = (secondAtEnd ? before : after).ToArray(),
                    Second = (secondAtEnd ? after : before).ToArray(),
                    SecondAtEnd = secondAtEnd,
                    NodesAtEnd = nodesAtEnd
                };
                if (ModifyTelescope(res, 1.001 * res.Value) == null && ModifyTelescope(res, 0.999 * res.Value) == null) return null;
                return res;
            }

            public override Path ModifyTelescope(Telescope telescope, double value, DistanceMode mode = DistanceMode.MoveSecond)
            {
                if (!(value > 0) || double.IsInfinity(value) || (telescope.IsBend && value > 2 * Math.PI - 1e-6)) return null;
                double difference = value - telescope.Value;
                double secondPart = mode == DistanceMode.MoveSecond ? 1.0 : mode == DistanceMode.Symmetric ? 0.5 : 0.0;
                double moveEnd = difference * (telescope.SecondAtEnd ? secondPart : 1.0 - secondPart), moveStart = moveEnd - difference;
                int index = telescope.Index;
                Ellipse bend = path.Curve(index) as Ellipse;
                ModOp Movement(double amount)
                {
                    if (bend != null) return ModOp.Rotate(bend.Center, Math.Sign(bend.SweepParameter) * bend.Plane.Normal, new SweepAngle(amount));
                    return ModOp.Translate(amount * path.Curve(index).StartDirection.Normalized);
                }
                ModOp atEnd = Movement(moveEnd), atStart = Movement(moveStart);
                if (telescope.NodesAtEnd != null)
                {   // a closed path: lines, which are cut by the plane, may change their direction
                    double length = path.Curve(index).Length;
                    if (length + difference < Precision.eps) return null;
                    State state = Unchanged();
                    for (int k = 0; k < nodes.Count; k++) state.Nodes[k] = (telescope.NodesAtEnd[k] ? atEnd : atStart) * nodes[k].Position;
                    for (int i = 0; i < edges.Count; i++) state.Movement[i] = telescope.NodesAtEnd[i] ? atEnd : atStart;
                    return MakePath(state);
                }
                ICurve[] curves = new ICurve[count];
                for (int i = 0; i < count; i++)
                {
                    curves[i] = path.Curve(i).Clone();
                    if (i != index) ((IGeoObject)curves[i]).Modify(i > index ? atEnd : atStart);
                }
                if (bend != null)
                {
                    double newSweep = sweep[index] + difference;
                    if (newSweep * bend.MajorRadius < Precision.eps || newSweep > 2 * Math.PI - 1e-6) return null;
                    double sign = Math.Sign(bend.SweepParameter);
                    ((Ellipse)curves[index]).SetArcPlaneCenterRadiusAngles(bend.Plane, bend.Center, bend.MajorRadius, bend.StartParameter + sign * moveStart, sign * newSweep);
                }
                else
                {
                    if (path.Curve(index).Length + difference < Precision.eps) return null;
                    ((Line)curves[index]).SetTwoPoints(atStart * path.Curve(index).StartPoint, atEnd * path.Curve(index).EndPoint);
                }
                Path result = (Path)path.Clone(); // also clones the attributes
                result.Set(curves);
                return result;
            }
            #endregion

            #region angles
            public override LineAngle GetLineAngle(int index, bool atEnd)
            {
                if (isArc[index]) return null;
                int line = LastPart(edgeOf[index], atEnd), node = NodeAt(line, atEnd), other = Neighbour(line, atEnd);
                if (other < 0 || edges[other].IsArc || IsParallel(edges[line].Direction, edges[other].Direction)) return null;
                double sign = atEnd ? 1.0 : -1.0;
                GeoVector lineDirection = -sign * edges[line].Direction, referenceDirection = sign * edges[other].Direction;
                return new LineAngle
                {
                    Line = GetSegment(index).ToArray(),
                    AtEnd = atEnd,
                    Reference = edges[other].Curves[0],
                    Arc = nodes[node].Arcs,
                    Pivot = nodes[node].Radius > 0 ? nodes[node].Center : nodes[node].Position,
                    LineDirection = lineDirection,
                    ReferenceDirection = referenceDirection,
                    Value = Math.Atan2((referenceDirection ^ lineDirection).Length, referenceDirection * lineDirection),
                    Side = 1.0
                };
            }

            public override Path ModifyLineAngle(LineAngle angle, double value)
            {
                if (!(value > 0 && value < Math.PI)) return null;
                if (Math.Abs(value - angle.Value) < 1e-12) return (Path)path.Clone();
                GeoVector axis = (angle.ReferenceDirection ^ angle.LineDirection).Normalized;
                ModOp rotation = ModOp.Rotate(angle.Pivot, axis, new SweepAngle(value - angle.Value));
                int line = LastPart(edgeOf[angle.Line[0]], angle.AtEnd), node = NodeAt(line, angle.AtEnd), reference = edgeOf[angle.Reference];
                int last = LastPart(line, !angle.AtEnd), farNode = NodeAt(last, !angle.AtEnd), behind = Neighbour(last, !angle.AtEnd);
                State state = Unchanged();
                GeoVector direction = rotation * angle.LineDirection;
                GeoPoint onLine = rotation * nodes[node].Position;
                // the intersection point of the rotated line with another line in the same plane
                bool TryIntersect(int other, out GeoPoint p)
                {
                    GeoVector normal = direction ^ edges[other].Direction;
                    p = onLine;
                    if (normal.Length < angularPrecision) return false;
                    p = onLine + ((((nodes[other].Position - onLine) ^ edges[other].Direction) * normal) / (normal * normal)) * direction;
                    return true;
                }
                if (nodes[node].Radius > 0)
                {
                    if (!TryIntersect(reference, out state.Nodes[node])) return null;
                }
                for (int i = line; i != last; i = Neighbour(i, !angle.AtEnd))
                {
                    int division = NodeAt(i, !angle.AtEnd);
                    state.Nodes[division] = rotation * nodes[division].Position;
                }
                if (behind >= 0 && !edges[behind].IsArc && Math.Abs(axis * edges[behind].Direction) < angularPrecision)
                {   // as in a planar path: the other end slides along the next line
                    if (!TryIntersect(behind, out state.Nodes[farNode])) return null;
                }
                else
                {
                    state.Nodes[farNode] = rotation * nodes[farNode].Position;
                    if (closed)
                    {   // the next line changes its direction
                        if (edges[behind].IsArc) return null;
                    }
                    else
                    {   // the rest of the path is also rotated
                        for (int i = behind, k = farNode; i >= 0; i = Neighbour(i, !angle.AtEnd))
                        {
                            k = NodeAt(i, !angle.AtEnd);
                            state.Nodes[k] = rotation * nodes[k].Position;
                            state.Movement[i] = rotation;
                        }
                    }
                }
                return MakePath(state);
            }
            #endregion

            #region vertices
            public override Path MoveVertex(int index, GeoPoint position)
            {
                if (index < 0 || index > count) return null;
                if (closed) index %= count;
                GeoPoint GetVertex(Path p) => index < count ? p.Curve(index).StartPoint : p.EndPoint;
                GeoVector move = position - GetVertex(path);
                if (move.Length < Precision.eps) return (Path)path.Clone();
                int node;
                if (index == count) node = nodes.Count - 1;
                else if (edgeOf[index] >= 0 && edges[edgeOf[index]].Curves[0] == index) node = edgeOf[index];
                else if (nodeOf[index] >= 0 && nodes[nodeOf[index]].Arcs[0] == index) node = nodeOf[index];
                else return null; // the arc is only divided here
                if (nodes[node].Radius == 0.0) return MoveNode(node, move);
                // The contact point of a rounding: the position of the corner is determined iteratively, because its angle might change
                for (int i = 0; i < 50; i++)
                {
                    Path result = MoveNode(node, move);
                    if (result == null) return null;
                    GeoVector difference = position - GetVertex(result);
                    if (difference.Length < 1e-9 * extent) return result;
                    move += difference;
                }
                return null;
            }

            private Path MoveNode(int node, GeoVector move)
            {
                int before = EdgeBefore(node), behind = EdgeBehind(node);
                int[] adjacent = new[] { before, behind }.Where(i => i >= 0).Distinct().ToArray();
                bool KeepsDirection(int edge)
                {   // a line, which is not part of a right angle or connected to a rigid arc, behaves like in a polyline: its other end is fixed
                    if (edges[edge].IsArc || IsDivision(node)) return true;
                    return HasFixedAngle(NodeAt(LastPart(edge, false), false)) || HasFixedAngle(NodeAt(LastPart(edge, true), true));
                }
                int[] kept = adjacent.Where(KeepsDirection).ToArray();
                if (kept.Length > 0)
                {
                    State state = MoveEdges(kept.ToDictionary(i => i, i => move), null, false, new HashSet<int>(adjacent.Except(kept)));
                    // moving all vertices is not a modification
                    if (state != null && !(closed && Enumerable.Range(0, nodes.Count).All(k => (state.Nodes[k] - nodes[k].Position - move).Length < 1e-6 * move.Length)))
                    {
                        state.Nodes[node] = nodes[node].Position + move;
                        return MakePath(state);
                    }
                    if (adjacent.Any(i => edges[i].IsArc)) return null;
                }
                State single = Unchanged();
                single.Nodes[node] = nodes[node].Position + move;
                return MakePath(single);
            }

            /// <summary>Is there a right angle or a tangential or perpendicular connection to a rigid arc?</summary>
            private bool HasFixedAngle(int node)
            {
                int before = EdgeBefore(node), behind = EdgeBehind(node);
                if (before < 0 || behind < 0) return false;
                if (edges[before].IsArc || edges[behind].IsArc) return joints[edges[before].Curves[edges[before].Curves.Length - 1]] != Joint.Connected;
                return Math.Abs(edges[before].Direction * edges[behind].Direction) < angularPrecision;
            }
            #endregion

            #region corners
            internal override bool IsCornerJoint(int joint)
            {
                int next = Next(joint);
                GeoVector dir1 = path.Curve(joint).EndDirection.Normalized, dir2 = path.Curve(next).StartDirection.Normalized;
                if ((dir1 ^ dir2).Length <= 1e-3) return false;
                // a line and an arc or two arcs must have a common plane
                return (!isArc[joint] && !isArc[next]) || GetPlanarPart(new[] { joint, next }) != null;
            }

            public override Path RoundCorners(IEnumerable<int> corners, double radius)
            {
                if (!(radius > Precision.eps) || double.IsInfinity(radius)) return null;
                SpatialTrimming trimming = new SpatialTrimming(this);
                foreach (int i in corners.Distinct())
                {
                    if (!IsCornerJoint(i)) return null;
                    ParametricPath part = GetPlanarPart(new[] { i, Next(i) });
                    Ellipse arc = part?.MakeFillet(0, 1, radius, out trimming.End[i], out trimming.Start[Next(i)]);
                    if (arc == null) return null;
                    if (!isArc[i]) trimming.End[i] *= part.size; // normalized
                    if (!isArc[Next(i)]) trimming.Start[Next(i)] *= part.size;
                    trimming.Insert(i, arc);
                }
                return trimming.MakePath();
            }

            public override Path ChamferCorners(IEnumerable<int> corners, double distance, double secondDistance)
            {
                if (!(distance > Precision.eps && secondDistance > Precision.eps)) return null;
                SpatialTrimming trimming = new SpatialTrimming(this);
                foreach (int i in corners.Distinct())
                {
                    int j = Next(i);
                    if (!IsCornerJoint(i)) return null;
                    trimming.End[i] -= distance / (path.Curve(i) is Ellipse arc1 ? arc1.MajorRadius : 1.0);
                    trimming.Start[j] = secondDistance / (path.Curve(j) is Ellipse arc2 ? arc2.MajorRadius : 1.0);
                    if (trimming.End[i] < 0 || trimming.Start[j] > trimming.Length(j)) return null;
                    trimming.Insert(i, Line.TwoPoints(trimming.PointAt(i, trimming.End[i]), trimming.PointAt(j, trimming.Start[j])));
                }
                return trimming.MakePath();
            }

            internal override bool IsRemovable(IList<int> segment)
            {
                int first = segment[0], last = segment[segment.Count - 1];
                if (!closed && (first == 0 || last == count - 1)) return false;
                int previous = Previous(first), next = Next(last);
                if (previous == next || segment.Contains(previous)) return false;
                ParametricPath part = GetPlanarPart(new[] { previous }.Concat(segment).Concat(new[] { next }));
                return part != null && !part.closed && part.IsRemovable(Enumerable.Range(1, segment.Count).ToArray());
            }

            public override Path RemoveCurves(IEnumerable<int> curves)
            {
                HashSet<int> toRemove = new HashSet<int>(curves);
                if (toRemove.Count == 0 || toRemove.Count >= count) return null;
                SpatialTrimming trimming = new SpatialTrimming(this);
                trimming.Removed.UnionWith(toRemove);
                foreach (int first in toRemove)
                {
                    if ((closed || first > 0) && toRemove.Contains(Previous(first))) continue; // not the first one of consecutive curves
                    List<int> consecutive = new List<int> { first };
                    while (toRemove.Contains(Next(consecutive[consecutive.Count - 1]))) consecutive.Add(Next(consecutive[consecutive.Count - 1]));
                    int last = consecutive[consecutive.Count - 1];
                    if (!closed && (first == 0 || last == count - 1 || last < first)) return null;
                    int previous = Previous(first), next = Next(last);
                    if (previous == next) return null;
                    ParametricPath part = GetPlanarPart(new[] { previous }.Concat(consecutive).Concat(new[] { next }));
                    if (part == null || !part.TryGetExtension(0, part.count - 1, path.Curve(consecutive[consecutive.Count / 2]).PointAt(0.5), out double end, out double start)) return null;
                    trimming.End[previous] = isArc[previous] ? end : end * part.size;
                    trimming.Start[next] = isArc[next] ? start : start * part.size;
                }
                return trimming.MakePath();
            }

            /// <summary>
            /// Creates a path from trimmed, removed and inserted curves. The positions on the curves are lengths for lines and (positive) angles for arcs
            /// </summary>
            private class SpatialTrimming
            {
                private readonly Spatial owner;
                public readonly double[] Start, End;
                public readonly HashSet<int> Removed = new HashSet<int>();
                private readonly Dictionary<int, ICurve> inserted = new Dictionary<int, ICurve>();

                public SpatialTrimming(Spatial owner)
                {
                    this.owner = owner;
                    Start = new double[owner.count];
                    End = Enumerable.Range(0, owner.count).Select(Length).ToArray();
                }

                public double Length(int i) => owner.isArc[i] ? owner.sweep[i] : owner.path.Curve(i).Length;

                public GeoPoint PointAt(int i, double position)
                {
                    ICurve curve = owner.path.Curve(i);
                    if (!(curve is Ellipse arc)) return curve.StartPoint + position * curve.StartDirection.Normalized;
                    return ModOp.Rotate(arc.Center, Math.Sign(arc.SweepParameter) * arc.Plane.Normal, new SweepAngle(position)) * arc.StartPoint;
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
                            bool startModified = Start[i] != 0.0, endModified = End[i] != Length(i), vanished = false;
                            if (startModified || endModified)
                            {
                                double length = End[i] - Start[i], scaled = curve is Ellipse e ? e.MajorRadius * length : length;
                                vanished = Math.Abs(scaled) < Precision.eps && startModified && endModified;
                                if (!vanished && scaled < Precision.eps) return null;
                                if (curve is Ellipse arc)
                                {
                                    if (length > 2 * Math.PI - 1e-6) return null;
                                    double sign = Math.Sign(arc.SweepParameter);
                                    arc.SetArcPlaneCenterRadiusAngles(arc.Plane, arc.Center, arc.MajorRadius, arc.StartParameter + sign * Start[i], sign * length);
                                }
                                else ((Line)curve).SetTwoPoints(startModified ? PointAt(i, Start[i]) : curve.StartPoint, endModified ? PointAt(i, End[i]) : curve.EndPoint);
                            }
                            if (!vanished) curves.Add(curve);
                        }
                        if (inserted.TryGetValue(i, out ICurve toInsert)) curves.Add(toInsert);
                    }
                    if (curves.Count == 0) return null;
                    Path result = (Path)owner.path.Clone(); // also clones the attributes
                    result.Set(curves.ToArray());
                    return result.IsClosed == owner.closed ? result : null;
                }
            }
            #endregion
        }
    }
}
