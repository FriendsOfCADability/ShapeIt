using CADability.Curve2D;
using CADability.GeoObject;
using CADability.Shapes;
using System.Linq;

namespace CADability.Tests
{
    /// <summary>
    /// Surfaces which have no entity in STEP (here a <see cref="SweptCircleSurface"/>) are exported as approximating NURBS
    /// surfaces over their domain, see <see cref="ISurfaceImpl.Approximate"/>.
    /// </summary>
    [TestClass]
    public class SurfaceStepExportTests
    {
        private static SweptCircleSurface WavyPipe()
        {
            GeoPoint[] points = new GeoPoint[7];
            for (int i = 0; i < points.Length; i++) points[i] = new GeoPoint(3.0 * i, 2.0 * System.Math.Sin(0.9 * i), 1.0);
            BSpline spine = BSpline.Construct();
            spine.ThroughPoints(points, 3, false);
            return new SweptCircleSurface(spine, 1.0);
        }

        [TestMethod]
        public void the_approximation_has_the_same_uv_system_and_the_requested_precision()
        {
            SweptCircleSurface pipe = WavyPipe();
            BoundingRect domain = new BoundingRect(0.1, 0.0, 0.9, 2.0 * System.Math.PI);
            NurbsSurface ns = pipe.Approximate(domain.Left, domain.Right, domain.Bottom, domain.Top, 1e-6);
            Assert.IsNotNull(ns);
            System.Random rnd = new System.Random(17);
            for (int i = 0; i < 500; i++)
            {
                GeoPoint2D uv = new GeoPoint2D(domain.Left + rnd.NextDouble() * domain.Width, domain.Bottom + rnd.NextDouble() * domain.Height);
                Assert.AreEqual(0.0, ns.PointAt(uv) | pipe.PointAt(uv), 2e-6, $"at {uv}");
            }
            // the same orientation
            GeoPoint2D mid = domain.GetCenter();
            Assert.IsTrue(ns.GetNormal(mid).Normalized * pipe.GetNormal(mid).Normalized > 0.999, "same orientation");
        }

        /// <summary>
        /// Faces on the pipe are exported as ADVANCED_FACEs on NURBS surfaces, also when they cross v=0, the seam of the
        /// pipe, or span more than pi.
        /// </summary>
        [TestMethod]
        public void faces_on_a_pipe_are_exported_with_nurbs_surfaces()
        {
            foreach (BoundingRect domain in new[] { new BoundingRect(0.1, 0.5, 0.9, 2.5), new BoundingRect(0.1, -1.0, 0.9, 4.0) })
            {
                Face face = Face.MakeFace(WavyPipe(), domain);
                Assert.IsNotNull(face);
                Project pr = Project.CreateSimpleProject();
                pr.GetActiveModel().Add(face);
                string step = System.Text.Encoding.UTF8.GetString(new ExportStep().WriteToByteArray(pr));
                string name = $"{domain.Bottom}..{domain.Top}";
                Assert.IsTrue(step.Contains("ADVANCED_FACE"), $"a face for {name}");
                Assert.IsTrue(step.Contains("B_SPLINE_SURFACE_WITH_KNOTS"), $"the pipe is exported as a NURBS surface for {name}");
            }
        }

        /// <summary>
        /// The flank of a thread with many turns needs more than 400 intervals along the helix. The refinement used to stop
        /// there and to return the coarse approximation of the previous step, which was more than 1e-3 off.
        /// </summary>
        [TestMethod]
        [DataRow(15)]
        [DataRow(50)]
        public void the_approximation_of_a_long_thread_has_the_requested_precision(int turns)
        {
            Axis axis = new Axis(GeoPoint.Origin, GeoVector.ZAxis);
            HelicalSweepSurface flank = new HelicalSweepSurface(Line.TwoPoints(new GeoPoint(4, 0, 0), new GeoPoint(5, 0, 0.6)), 1.5, axis);
            double vmax = turns * 2.0 * System.Math.PI;
            NurbsSurface ns = flank.Approximate(0.0, 1.0, 0.0, vmax, 1e-6);
            Assert.IsNotNull(ns);
            System.Random rnd = new System.Random(17);
            for (int i = 0; i < 2000; i++)
            {
                GeoPoint2D uv = new GeoPoint2D(rnd.NextDouble(), rnd.NextDouble() * vmax);
                Assert.AreEqual(0.0, ns.PointAt(uv) | flank.PointAt(uv), 2e-6, $"at {uv}");
            }
        }

        /// <summary>
        /// A thread with 15 turns must survive the export to and the import from STEP. The edges are exported precisely, so
        /// the imported solid was inconsistent when the surfaces of the flanks were not.
        /// </summary>
        [TestMethod]
        [DataRow(1.5)]
        [DataRow(-1.5)]
        public void a_long_thread_is_consistent_after_the_step_round_trip(double pitch)
        {
            Plane plane = new Plane(GeoPoint.Origin, GeoVector.XAxis, GeoVector.ZAxis);
            Polyline2D profile = new Polyline2D([new GeoPoint2D(4, 0), new GeoPoint2D(5, 0.5), new GeoPoint2D(5, 0.7), new GeoPoint2D(4, 1.2), new GeoPoint2D(4, 0)]);
            Face face = Face.MakeFace(new PlaneSurface(plane), new SimpleShape(new Border(profile)));
            Shell shell = Make3D.MakeHelicalSolid(face, new Axis(GeoPoint.Origin, GeoVector.ZAxis), pitch, 22.5, 0.0, true);
            Assert.IsNotNull(shell);
            // the flanks consist of half turns, a boolean operation would also combine them to long faces
            shell.CombineConnectedFaces();
            HelicalSweepSurface[] flanks = shell.Faces.Select(f => f.Surface).OfType<HelicalSweepSurface>().ToArray();
            Assert.AreEqual(2, flanks.Length, "one face for each flank");
            Solid thread = Solid.MakeSolid(shell);
            double volume = thread.Volume(0.001);
            Project pr = Project.CreateSimpleProject();
            pr.GetActiveModel().Add(thread);
            string file = System.IO.Path.GetTempFileName();
            try
            {
                new ExportStep().WriteToFile(file, pr);
                GeoObjectList imported = new ImportStep().Read(file);
                Assert.AreEqual(1, imported.Count);
                Solid solid = imported[0] as Solid;
                Assert.IsNotNull(solid);
                Assert.AreEqual(0, solid.Shells[0].OpenEdges.Length, "closed");
                Assert.IsTrue(solid.Shells[0].CheckConsistency(), "consistent");
                Assert.AreEqual(volume, solid.Volume(0.001), 1e-4 * volume);
                foreach (NurbsSurface ns in solid.Shells[0].Faces.Select(f => f.Surface).OfType<NurbsSurface>())
                {
                    ns.GetNaturalBounds(out double umin, out double umax, out double vmin, out double vmax);
                    for (int i = 0; i <= 500; i++)
                    {
                        GeoPoint p = ns.PointAt(new GeoPoint2D((umin + umax) / 2.0, vmin + i * (vmax - vmin) / 500));
                        double distance = flanks.Min(s => s.PointAt(s.PositionOf(p)) | p);
                        Assert.AreEqual(0.0, distance, 1e-5, $"the flank at {p}");
                    }
                }
            }
            finally
            {
                System.IO.File.Delete(file);
            }
        }
    }
}
