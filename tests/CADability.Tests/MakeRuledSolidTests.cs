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
