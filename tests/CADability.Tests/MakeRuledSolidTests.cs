using CADability;
using CADability.GeoObject;
using System;
using System.IO;
using System.Linq;
using Path = CADability.GeoObject.Path;

namespace CADability.Tests
{
    /// <summary>
    /// <see cref="Make3D.MakeRuledSolid"/> and <see cref="Make3D.MakeRuledShell"/> with paths of a different number of
    /// segments: some segments must be connected with a vertex of the other path.
    /// </summary>
    [TestClass]
    public class MakeRuledSolidTests
    {
        // Between two parallel planes the section area is quadratic in the height, so Simpson's rule is exact. The section
        // areas are 45.461215, 31.828144 and 16.105956, the distance of the planes is 2.
        private const double QuarterCircleToRingVolume = 62.959916;

        private static string TestFile => System.IO.Path.Combine(AppContext.BaseDirectory, "Files", "CDB", "RuledSolidDifferentSegments.cdb.json");

        /// <summary>A quarter of a disk (3 segments) and a quarter of a ring (4 segments) in parallel planes.</summary>
        private static Path[] QuarterCircleAndRing()
        {
            Path[] paths = Project.ReadFromFile(TestFile, "cdb").GetActiveModel().AllObjects.OfType<Path>()
                .Select(p => (Path)p.Clone()).ToArray();
            CollectionAssert.AreEquivalent(new[] { 3, 4 }, paths.Select(p => p.CurveCount).ToArray());
            return paths;
        }

        private static Path Polygon(bool closed, double z, params (double x, double y)[] points)
        {
            GeoPoint P(int i) => new GeoPoint(points[i % points.Length].x, points[i % points.Length].y, z);
            Path path = Path.Construct();
            path.Set(Enumerable.Range(0, closed ? points.Length : points.Length - 1).Select(i => (ICurve)Line.TwoPoints(P(i), P(i + 1))).ToArray());
            return path;
        }

        private static void AssertSound(Solid solid, int faces, double volume)
        {
            Assert.IsNotNull(solid, "no solid created");
            Shell shell = solid.Shells[0];
            Assert.AreEqual(faces, shell.Faces.Length);
            Assert.IsTrue(shell.CheckConsistency(), "the shell is not consistent");
            Assert.AreEqual(0, shell.OpenEdgesExceptPoles.Length, "the shell is not closed");
            Assert.AreEqual(volume, solid.Volume(1e-4), volume * 1e-5);
        }

        [TestMethod]
        [DataRow(0, 1)]
        [DataRow(1, 0)]
        public void quarter_circle_and_quarter_ring(int first, int second)
        {
            Path[] paths = QuarterCircleAndRing();
            AssertSound(Make3D.MakeRuledSolid(paths[first], paths[second], null), 6, QuarterCircleToRingVolume);
        }

        [TestMethod]
        public void opposite_orientation_and_other_start_segment()
        {
            Path[] paths = QuarterCircleAndRing();
            ((ICurve)paths[1]).Reverse();
            ICurve[] curves = paths[1].Curves.Select(c => c.Clone()).ToArray();
            paths[1].Set(curves.Skip(2).Concat(curves.Take(2)).ToArray());
            AssertSound(Make3D.MakeRuledSolid(paths[0], paths[1], null), 6, QuarterCircleToRingVolume);
        }

        [TestMethod]
        public void the_paths_are_not_modified()
        {
            Path[] paths = QuarterCircleAndRing();
            GeoPoint[][] before = paths.Select(p => p.Curves.Select(c => c.StartPoint).ToArray()).ToArray();
            Make3D.MakeRuledSolid(paths[0], paths[1], null);
            Make3D.MakeRuledSolid(paths[1], paths[0], null);
            for (int i = 0; i < paths.Length; i++)
                CollectionAssert.AreEqual(before[i], paths[i].Curves.Select(c => c.StartPoint).ToArray());
        }

        [TestMethod]
        public void the_triangulation_respects_the_pole()
        {
            Path[] paths = QuarterCircleAndRing();
            Solid solid = Make3D.MakeRuledSolid(paths[0], paths[1], null);
            foreach (Face face in solid.Shells[0].Faces.Where(f => f.Surface is RuledSurface))
            {
                face.GetTriangulation(0.01, out GeoPoint[] points, out _, out int[] indices, out _);
                double area = 0.0;
                for (int i = 0; i < indices.Length; i += 3)
                    area += ((points[indices[i + 1]] - points[indices[i]]) ^ (points[indices[i + 2]] - points[indices[i]])).Length / 2.0;
                bool isCone = face.Surface.GetVSingularities().Length == 1;
                Assert.AreEqual(isCone ? 10.556 : 25.485, area, 0.05);
            }
        }

        [TestMethod]
        public void cut_across_the_profiles()
        {
            Path[] paths = QuarterCircleAndRing();
            Solid solid = Make3D.MakeRuledSolid(paths[0], paths[1], null);
            Solid box = Make3D.MakeBox(new GeoPoint(15, 30, -3), 20 * GeoVector.XAxis, 8 * GeoVector.YAxis, 6 * GeoVector.ZAxis);
            Solid[] outside = Solid.Subtract((Solid)solid.Clone(), (Solid)box.Clone());
            Solid[] inside = Solid.Intersect((Solid)solid.Clone(), (Solid)box.Clone());
            Assert.AreEqual(1, outside.Length);
            Assert.AreEqual(1, inside.Length);
            Assert.AreEqual(QuarterCircleToRingVolume, outside[0].Volume(1e-4) + inside[0].Volume(1e-4), 1e-3);
        }

        /// <summary>Cuts the solid with the plane through <paramref name="origin"/> + height * normal by means of a box. The faces of
        /// the box are deliberately not square: their uv systems are scaled differently in u and v.</summary>
        private static void AssertCut(Solid solid, GeoPoint origin, GeoVector normal, double height, double volumeBelow)
        {
            normal.ArbitraryNormals(out GeoVector dirx, out GeoVector diry);
            dirx.Norm();
            diry.Norm();
            Solid box = Make3D.MakeBox(origin - 20 * dirx - 25 * diry - 5 * normal, 40 * dirx, 60 * diry, (5 + height) * normal);
            double volumeAbove = solid.Volume(1e-4) - volumeBelow;
            Solid[] above = Solid.Subtract((Solid)solid.Clone(), (Solid)box.Clone());
            Solid[] below = Solid.Intersect((Solid)solid.Clone(), (Solid)box.Clone());
            Assert.AreEqual(1, above.Length);
            Assert.AreEqual(1, below.Length);
            Assert.AreEqual(0, above[0].Shells[0].OpenEdgesExceptPoles.Length);
            Assert.AreEqual(0, below[0].Shells[0].OpenEdgesExceptPoles.Length);
            // compare both parts: the sum is also correct when the section face is wrong
            Assert.AreEqual(volumeAbove, above[0].Volume(1e-4), 1e-4);
            Assert.AreEqual(volumeBelow, below[0].Volume(1e-4), 1e-4);
        }

        /// <summary>A sector of a disk with its corner at (x, y, z), starting in x direction or at the provided angle.</summary>
        private static Path Sector(double x, double y, double z, double radius, double sweep, double start = 0.0)
        {
            Plane plane = new Plane(new GeoPoint(x, y, z), GeoVector.XAxis, GeoVector.YAxis);
            Ellipse arc = Ellipse.Construct();
            arc.SetArcPlaneCenterRadiusAngles(plane, plane.Location, radius, start, sweep);
            Path path = Path.Construct();
            path.Set(new ICurve[] { Line.TwoPoints(plane.Location, arc.StartPoint), arc, Line.TwoPoints(arc.EndPoint, plane.Location) });
            return path;
        }

        [TestMethod]
        [DataRow(0.5)]
        [DataRow(1.0)]
        [DataRow(1.3)]
        public void cut_parallel_to_the_profiles(double height)
        {
            // one of the ruled faces is a cone with a pole
            Path[] paths = QuarterCircleAndRing();
            Solid solid = Make3D.MakeRuledSolid(paths[0], paths[1], null);
            double y = Math.Min(paths[0].StartPoint.y, paths[1].StartPoint.y);
            // the section area a0 + a1*t + a2*t*t with t = height / 2 through the three areas given above
            const double a0 = 45.461215, am = 31.828144, ae = 16.105956;
            double a1 = 4 * am - 3 * a0 - ae, a2 = 2 * a0 + 2 * ae - 4 * am, t = height / 2;
            AssertCut(solid, new GeoPoint(27, y, 3), GeoVector.YAxis, height, 2 * (a0 * t + a1 * t * t / 2 + a2 * t * t * t / 3));
        }

        [TestMethod]
        [DataRow(0.5, 8.86845)]
        [DataRow(1.0, 15.96976)]
        [DataRow(1.3, 19.46400)]
        public void cut_between_arcs_with_different_axes(double height, double volumeBelow)
        {   // the section of the ruled face is a circular arc
            Solid solid = Make3D.MakeRuledSolid(Sector(0, 0, 0, 5, Math.PI / 2), Sector(1, 0.5, 2, 3, Math.PI / 2), null);
            AssertCut(solid, GeoPoint.Origin, GeoVector.ZAxis, height, volumeBelow);
        }

        [TestMethod]
        [DataRow(0.5, 9.23350)]
        [DataRow(1.0, 17.34996)]
        [DataRow(1.3, 21.71543)]
        public void cut_between_arcs_with_different_sweep_angles(double height, double volumeBelow)
        {   // the section of the ruled face is close to a circular arc, but it is none
            Solid solid = Make3D.MakeRuledSolid(Sector(0, 0, 0, 5, Math.PI / 2), Sector(0, 0, 2, 4, 0.45 * Math.PI), null);
            AssertCut(solid, GeoPoint.Origin, GeoVector.ZAxis, height, volumeBelow);
        }

        [TestMethod]
        [DataRow(5.0, 0.01)]
        [DataRow(5.0, 0.2)]
        [DataRow(5.0, -0.2)]
        [DataRow(5.0, 0.8)]
        [DataRow(3.0, 0.2)]
        [DataRow(3.0, 0.8)]
        public void arcs_on_a_common_axis_rotated_against_each_other(double upperRadius, double rotation)
        {   // each section is a sector of 90 degrees, its radius is the distance of a connecting line from the axis
            double volume(double height)
            {
                double t = height / 2;
                double integral = 25 * (t - t * t + t * t * t / 3) + upperRadius * upperRadius * t * t * t / 3
                    + 2 * 5 * upperRadius * Math.Cos(rotation) * (t * t / 2 - t * t * t / 3);
                return 2 * Math.PI / 4 * integral;
            }
            Solid solid = Make3D.MakeRuledSolid(Sector(0, 0, 0, 5, Math.PI / 2), Sector(0, 0, 2, upperRadius, Math.PI / 2, rotation), null);
            AssertSound(solid, 5, volume(2));
            foreach (double height in new[] { 0.5, 1.0, 1.3 })
                AssertCut(solid, GeoPoint.Origin, GeoVector.ZAxis, height, volume(height));
        }

        [TestMethod]
        // the angles of the second arc, the first one goes from 0 to 90 degrees
        [DataRow(0.0, 90.0, true)]
        [DataRow(360.0, 90.0, true)]
        [DataRow(10.0, 90.0, false)]
        [DataRow(180.0, 90.0, false)] // the lines meet in a point between the arcs
        [DataRow(0.0, 80.0, false)]
        [DataRow(10.0, 80.0, false)] // the same end
        [DataRow(0.0, -270.0, false)] // the same start and end, but the other way round
        [DataRow(90.0, -90.0, false)]
        public void cylinder_or_cone_only_between_arcs_with_the_same_angles(double start, double sweep, bool simple)
        {
            Ellipse arc(double z, double radius, double a, double sw, bool reversedPlane)
            {   // the plane with the reversed normal describes the same arc
                Plane plane = new Plane(new GeoPoint(0, 0, z), GeoVector.XAxis, reversedPlane ? -GeoVector.YAxis : GeoVector.YAxis);
                double sign = reversedPlane ? -1 : 1;
                Ellipse res = Ellipse.Construct();
                res.SetArcPlaneCenterRadiusAngles(plane, plane.Location, radius, sign * a * Math.PI / 180, sign * sw * Math.PI / 180);
                return res;
            }
            foreach (double radius in new[] { 5.0, 3.0 })
                foreach (bool reversedPlane in new[] { false, true })
                {
                    ISurface surface = Make3D.MakeRuledSurface(arc(0, 5, 0, 90, false), arc(2, radius, start, sweep, reversedPlane));
                    Type expected = !simple ? typeof(RuledSurface) : radius == 5.0 ? typeof(CylindricalSurface) : typeof(ConicalSurface);
                    Assert.AreEqual(expected, surface.GetType());
                }
        }

        [TestMethod]
        public void cut_an_extruded_spline_with_a_scaled_plane()
        {   // SurfaceOfLinearExtrusion with a plane perpendicular to the direction of the extrusion
            BSpline spline = BSpline.Construct();
            spline.ThroughPoints(new[] { new GeoPoint(5, 0, 0), new GeoPoint(4, 3, 0), new GeoPoint(2.5, 3.2, 0), new GeoPoint(0, 5, 0) }, 3, false);
            ICurve curve = spline;
            Face face = Face.MakeFace(new PlaneSurface(Plane.XYPlane),
                new[] { Line.TwoPoints(GeoPoint.Origin, curve.StartPoint), curve, Line.TwoPoints(curve.EndPoint, GeoPoint.Origin) }.ToList());
            Solid solid = (Solid)Make3D.Extrude(face, 2 * GeoVector.ZAxis, null);
            Assert.IsTrue(solid.Shells[0].Faces.Any(f => f.Surface is SurfaceOfLinearExtrusion));
            AssertCut(solid, GeoPoint.Origin, GeoVector.ZAxis, 0.7, solid.Volume(1e-4) * 0.35);
            // a plane parallel to the direction of the extrusion: cut at x = 2.5, twice the area right of it
            Solid box = Make3D.MakeBox(new GeoPoint(-5, -20, -10), 7.5 * GeoVector.XAxis, 60 * GeoVector.YAxis, 40 * GeoVector.ZAxis);
            Solid[] left = Solid.Intersect((Solid)solid.Clone(), (Solid)box.Clone());
            Solid[] right = Solid.Subtract((Solid)solid.Clone(), (Solid)box.Clone());
            Assert.AreEqual(1, left.Length);
            Assert.AreEqual(1, right.Length);
            double area = 0.0; // of the part right of the plane, by the trapezoidal rule
            double u = curve.GetPlaneIntersection(new Plane(new GeoPoint(2.5, 0, 0), GeoVector.YAxis, GeoVector.ZAxis)).Single();
            const int n = 20000;
            for (int i = 0; i < n; i++)
            {
                GeoPoint p = curve.PointAt(u * i / n), q = curve.PointAt(u * (i + 1) / n);
                area += (p.x - q.x) * (p.y + q.y) / 2.0;
            }
            Assert.AreEqual(2 * area, right[0].Volume(1e-4), 1e-4);
            Assert.AreEqual(solid.Volume(1e-4) - 2 * area, left[0].Volume(1e-4), 1e-4);
        }

        [TestMethod]
        [DataRow(".cdb.json")]
        [DataRow(".stp")]
        public void written_and_read_again(string extension)
        {
            Path[] paths = QuarterCircleAndRing();
            Project project = Project.CreateSimpleProject();
            project.GetActiveModel().Add(Make3D.MakeRuledSolid(paths[0], paths[1], null));
            string file = System.IO.Path.Combine(System.IO.Path.GetTempPath(), Guid.NewGuid() + extension);
            try
            {
                Solid read;
                if (extension == ".stp")
                {
                    new ExportStep().WriteToFile(file, project);
                    read = new ImportStep().Read(file).OfType<Solid>().Single();
                }
                else
                {
                    project.WriteToFile(file);
                    read = Project.ReadFromFile(file).GetActiveModel().AllObjects.OfType<Solid>().Single();
                }
                AssertSound(read, 6, QuarterCircleToRingVolume);
            }
            finally
            {
                File.Delete(file);
            }
        }

        [TestMethod]
        public void triangle_and_square()
        {
            // The hypotenuse corresponds to one side of the square, the adjacent side is connected with a vertex. The section
            // areas are 8, 12 and 16.
            Path triangle = Polygon(true, 0.0, (0, 0), (4, 0), (0, 4));
            Path square = Polygon(true, 3.0, (0, 0), (4, 0), (4, 4), (0, 4));
            AssertSound(Make3D.MakeRuledSolid(triangle, square, null), 6, 36.0);
        }

        [TestMethod]
        public void equal_number_of_segments_is_connected_by_index()
        {
            Path lower = Polygon(true, 0.0, (0, 0), (4, 0), (4, 4), (0, 4));
            Path upper = Polygon(true, 3.0, (1, 1), (3, 1), (3, 3), (1, 3));
            AssertSound(Make3D.MakeRuledSolid(lower, upper, null), 6, 28.0);
        }

        [TestMethod]
        public void open_paths_make_a_shell()
        {
            Path lower = Polygon(false, 0.0, (0, 0), (4, 0), (4, 4));
            Path upper = Polygon(false, 3.0, (0, 0), (3, 0), (4, 1), (4, 4));
            Shell shell = Make3D.MakeRuledShell(lower, upper, null) as Shell;
            Assert.IsNotNull(shell);
            Assert.AreEqual(3, shell.Faces.Length);
            Assert.IsTrue(shell.CheckConsistency());
            Assert.AreEqual(2, shell.Edges.Count(e => e.SecondaryFace != null), "the three faces are connected by two edges");
        }
    }
}
