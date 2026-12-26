using CADability;
using CADability.GeoObject;
using System;
using System.Collections.Generic;
using System.Linq;

namespace ShapeIt
{
    /// <summary>
    /// Finds the cylindrical faces of a shell which are similar to a given cylindrical face. All the faces found can be modified together with the
    /// given face, see <see cref="ParametricsRadiusAction.HaveCommonRadius(IEnumerable{Face}, out bool)"/>: they have the same radius, are on the
    /// same side of the material (hole or boss) and are fillets, if the given face is a fillet.
    /// </summary>
    public static class SimilarCylinders
    {
        /// <summary>
        /// What similar cylinders must have in common, from strict to loose. Each criterion includes all faces of the previous one.
        /// </summary>
        public enum Criterion
        {
            /// <summary>same radius, parallel axis and same length in the direction of the axis</summary>
            RadiusDirectionLength,
            /// <summary>same radius and parallel axis</summary>
            RadiusDirection,
            /// <summary>same radius</summary>
            Radius
        }

        /// <summary>
        /// The similar faces for one criterion
        /// </summary>
        public class Level
        {
            /// <summary>The strictest criterion which yields these faces</summary>
            public Criterion Criterion { get; internal set; }
            /// <summary>The faces found, without the face to compare with (and without the other parts of its cylinder)</summary>
            public List<Face> Faces { get; } = new List<Face>();
            /// <summary>Number of cylinders, a cylinder often consists of two or more faces</summary>
            public int Count { get; internal set; }
        }

        /// <summary>
        /// Find the faces similar to <paramref name="face"/> in the same shell. The result is ordered from strict to loose, a criterion which doesn't yield
        /// more faces than the previous one is omitted. The result is empty, if there are no similar faces.
        /// </summary>
        public static List<Level> Find(Face face)
        {
            List<Level> res = new List<Level>();
            if (!(face.Surface is ICylinder cylinder) || !(face.Owner is Shell shell)) return res;
            HashSet<Face> done = Shell.ConnectedSameGeometryFaces(new Face[] { face });
            GeoVector direction = cylinder.Axis.Direction;
            double length = AxialLength(done);

            List<(HashSet<Face> faces, Criterion criterion)> similar = new List<(HashSet<Face>, Criterion)>();
            foreach (Face candidate in shell.Faces)
            {
                if (done.Contains(candidate) || !(candidate.Surface is ICylinder other)) continue;
                if (!ParametricsRadiusAction.HaveCommonRadius(new Face[] { face, candidate }, out _)) continue;
                HashSet<Face> group = Shell.ConnectedSameGeometryFaces(new Face[] { candidate });
                group.ExceptWith(done);
                done.UnionWith(group);
                Criterion criterion = Criterion.Radius;
                if (Precision.SameDirection(direction, other.Axis.Direction, false))
                {
                    bool sameLength = Math.Abs(AxialLength(group) - length) <= Math.Max(Precision.eps, 1e-4 * length);
                    criterion = sameLength ? Criterion.RadiusDirectionLength : Criterion.RadiusDirection;
                }
                similar.Add((group, criterion));
            }

            foreach (Criterion criterion in new Criterion[] { Criterion.RadiusDirectionLength, Criterion.RadiusDirection, Criterion.Radius })
            {
                List<HashSet<Face>> groups = similar.Where(s => s.criterion <= criterion).Select(s => s.faces).ToList();
                if (groups.Count == (res.Count > 0 ? res[res.Count - 1].Count : 0)) continue; // nothing new
                Level level = new Level { Criterion = criterion, Count = groups.Count };
                foreach (HashSet<Face> group in groups) level.Faces.AddRange(group);
                res.Add(level);
            }
            return res;
        }

        /// <summary>
        /// The extent of the faces of a single cylinder in the direction of its axis
        /// </summary>
        private static double AxialLength(IEnumerable<Face> faces)
        {
            Axis axis = ((ICylinder)faces.First().Surface).Axis;
            GeoVector direction = axis.Direction.Normalized;
            double min = double.MaxValue, max = double.MinValue;
            void Add(GeoPoint p)
            {
                double d = (p - axis.Location) * direction;
                min = Math.Min(min, d);
                max = Math.Max(max, d);
            }
            foreach (Face face in faces)
            {
                if (face.Surface is CylindricalSurface)
                {   // v is the direction of the axis
                    BoundingRect domain = face.Domain;
                    Add(face.Surface.PointAt(new GeoPoint2D(domain.Left, domain.Bottom)));
                    Add(face.Surface.PointAt(new GeoPoint2D(domain.Left, domain.Top)));
                }
                else
                {   // the uv system of the non periodic cylinder is not aligned to the axis
                    foreach (Edge edge in face.Edges)
                    {
                        if (edge.Curve3D == null) continue;
                        const int steps = 16;
                        for (int i = 0; i <= steps; i++) Add(edge.Curve3D.PointAt(i / (double)steps));
                    }
                }
            }
            return max - min;
        }
    }
}
