using CADability.GeoObject;
using System.Runtime.CompilerServices;
using System.Text.RegularExpressions;
using IOPath = System.IO.Path;

namespace CADability.Tests
{
    /// <summary>
    /// Creation of single faces in the STEP import (Face.MakeFacesFromStepAdvancedFace).
    /// </summary>
    [TestClass]
    public class StepFaceTests
    {
        private static string StepFile(string name, [CallerFilePath] string thisFile = "")
            => IOPath.Combine(IOPath.GetDirectoryName(thisFile)!, "Files", "Step", name);

        private static IEnumerable<Face> Faces(GeoObjectList list)
        {
            foreach (IGeoObject go in list)
            {
                if (go is Face f) yield return f;
                else if (go is Shell s) foreach (Face sf in s.Faces) yield return sf;
                else if (go is Solid so) foreach (Shell sh in so.Shells) foreach (Face sf in sh.Faces) yield return sf;
                else if (go is Block b) foreach (Face bf in Faces(b.Children)) yield return bf;
            }
        }

        /// <summary>
        /// A spherical octant (the corner of a rounded box, tilted by 35 degrees) bounded by three quarter circles.
        /// The orientation of the sphere, which keeps the poles away from the outline, put the seam exactly through
        /// one corner. The face was then split at the seam, the circles were cut 6.5e-4 away from the corner and a
        /// 0.0013 long seam edge without a neighbour remained, which made CombineConnectedFaces fail for the whole shell.
        /// The seam must be rotated away from the vertices, as it is done for cylinders, cones and tori.
        /// </summary>
        [TestMethod]
        public void a_sphere_seam_through_a_corner_does_not_split_the_face()
        {
            ImportStep import = new ImportStep();
            GeoObjectList imported = import.Read(StepFile("sphere_octant_seam_vertex.stp"));
            Face face = Faces(imported).Single();
            Assert.IsInstanceOfType(face.Surface, typeof(SphericalSurface));
            Assert.AreEqual(3, face.AllEdges.Length, "the three quarter circles, no additional seam edge");
            Assert.IsTrue(face.CheckConsistency(), "consistent face");
            foreach (Edge edge in face.AllEdges)
            {
                Assert.IsNotNull(edge.Curve2D(face), "2d curve of each edge");
                Assert.IsTrue(edge.Curve3D.Length > 1.0, "the circles are not cut at the seam");
            }
        }

        /// <summary>
        /// A sphere made of two hemispheres, which are bounded by a great circle through the poles of the spherical surface
        /// (two half circles between the poles), like a sphere from Rhino. The import rotates the sphere to keep the poles
        /// away from the outline, so each hemisphere has a single open loop which runs once around the period and must be
        /// closed by one of the poles. Two errors made this fail:
        /// the pole was chosen by the area from the pole point, which has a meaningless sign when the loop is not parallel
        /// to the pole line, so one hemisphere was not imported; and the rotated sphere was always oriented inward, because
        /// its axes were left-handed, which is not repaired for faces with an open loop.
        /// </summary>
        [TestMethod]
        public void a_sphere_from_two_hemispheres_is_closed_and_oriented_outward()
        {
            ImportStep import = new ImportStep();
            GeoObjectList imported = import.Read(StepFile("sphere_two_hemispheres.stp"));
            Assert.AreEqual(0, import.Problems.Count, "import problems: " + string.Join("; ", import.Problems.Select(p => $"#{p.Key} {p.Value}")));
            Solid solid = imported.OfType<Solid>().Single();
            Assert.AreEqual(0, solid.Shells[0].OpenEdgesExceptPoles.Length, "closed");
            Assert.AreEqual(4.0 / 3.0 * Math.PI * 1000.0, solid.Volume(1e-3), 4.0, "the volume of the sphere, positive for outward normals");
            foreach (Face face in solid.Shells[0].Faces)
            {
                Assert.IsInstanceOfType(face.Surface, typeof(SphericalSurface));
                GeoPoint2D uv = face.Area.GetExtent().GetCenter();
                GeoPoint p = face.Surface.PointAt(uv);
                Assert.AreEqual(1.0, face.Surface.GetNormal(uv).Normalized * (p - GeoPoint.Origin).Normalized, 1e-6, "the normal points outward");
            }
        }

        /// <summary>
        /// The faces of a shell are created in parallel. Adjacent faces share curves, vertices and edges. This provoked several race
        /// conditions: a corrupted parameter dictionary, two vertices with the same number ("error in splitting loops"), and a
        /// consistency check while another thread connected the adjacent face. The order of the faces depended on the timing.
        /// </summary>
        [TestMethod]
        public void parallel_import_is_complete_and_in_the_order_of_the_file()
        {
            const int count = 24;
            string manySpheres = IOPath.Combine(IOPath.GetTempPath(), "many_hemispheres_" + Guid.NewGuid().ToString("N") + ".stp");
            WriteManyHemispheres(manySpheres, count);
            // the settings are loaded from the settings file of the user, who may have switched off the parallel import
            bool parallel = Settings.GlobalSettings.GetBoolValue("StepImport.Parallel", true);
            bool neverSave = SettingsGlobalFileName.neverSaveGlobalSettings;
            SettingsGlobalFileName.neverSaveGlobalSettings = true;
            Settings.GlobalSettings.SetValue("StepImport.Parallel", true);
            try
            {
                int[] expected = Enumerable.Range(1, count).Select(i => 1000 * i + 34).Concat(Enumerable.Range(1, count).Select(i => 1000 * i + 44)).ToArray();
                for (int run = 0; run < 5; run++) CheckFaces(manySpheres, expected, $"many hemispheres, run {run}");
                for (int run = 0; run < 100; run++) CheckFaces(StepFile("sphere_two_hemispheres.stp"), new[] { 34, 44 }, $"two hemispheres, run {run}");
            }
            finally
            {
                Settings.GlobalSettings.SetValue("StepImport.Parallel", parallel);
                SettingsGlobalFileName.neverSaveGlobalSettings = neverSave;
                File.Delete(manySpheres);
            }
        }

        /// <summary>
        /// Imports the file, which must contain a single closed solid with faces from the STEP items <paramref name="expected"/> in this order.
        /// </summary>
        private static void CheckFaces(string file, int[] expected, string message)
        {
            ImportStep import = new ImportStep();
            GeoObjectList imported = import.Read(file);
            Assert.AreEqual(0, import.Problems.Count, message + ", import problems: " + string.Join("; ", import.Problems.Select(p => $"#{p.Key} {p.Value}")));
            Shell shell = imported.OfType<Solid>().Single().Shells[0];
            Assert.AreEqual(0, shell.OpenEdgesExceptPoles.Length, message + ", closed");
            // a hemisphere may be split into two faces
            int[] items = shell.Faces.Select(f => ((CADability.UserInterface.IntegerProperty)f.UserData["StepImport.ItemNumber"]).IntegerValue).Distinct().ToArray();
            CollectionAssert.AreEqual(expected, items, message + ", the faces in the order of the file");
        }

        /// <summary>
        /// Vertex.Equals compares the number of the vertex, so the numbers must be unique, also for vertices created on different threads.
        /// </summary>
        [TestMethod]
        public void vertices_created_in_parallel_are_different()
        {
            Vertex[] vertices = new Vertex[1000000];
            Parallel.For(0, vertices.Length, i => vertices[i] = new Vertex(GeoPoint.Origin));
            Assert.AreEqual(vertices.Length, vertices.Select(v => v.GetHashCode()).Distinct().Count());
        }

        /// <summary>
        /// Writes copies of the sphere in sphere_two_hemispheres.stp (the items #1 to #44) with the item numbers shifted by 1000,
        /// 2000, ... and moved along the x-axis. All hemispheres are in the same closed shell, first the first halves of all spheres,
        /// then the second halves, so that different threads work on the two halves of a sphere at the same time.
        /// </summary>
        private static void WriteManyHemispheres(string file, int count)
        {
            List<string> result = new List<string>();
            List<string> lines = File.ReadAllLines(StepFile("sphere_two_hemispheres.stp")).ToList();
            int shell = lines.FindIndex(l => l.StartsWith("#50="));
            int first = lines.FindIndex(l => l.StartsWith("#1="));
            result.AddRange(lines.Take(first));
            for (int i = 1; i <= count; i++)
            {
                foreach (string line in lines.Skip(first).Take(shell - first))
                {
                    string copy = Regex.Replace(line, @"#(\d+)", m => "#" + (1000 * i + int.Parse(m.Groups[1].Value)));
                    result.Add(copy.Replace("CARTESIAN_POINT('',(0.,", $"CARTESIAN_POINT('',({30 * i}.,"));
                }
            }
            string faces = string.Join(",", new[] { 34, 44 }.SelectMany(face => Enumerable.Range(1, count).Select(i => "#" + (1000 * i + face))));
            result.AddRange(lines.Skip(shell).Select(l => l.Replace("(#34,#44)", "(" + faces + ")").Replace(",#4)", ",#1004)")));
            File.WriteAllLines(file, result);
        }
    }
}
