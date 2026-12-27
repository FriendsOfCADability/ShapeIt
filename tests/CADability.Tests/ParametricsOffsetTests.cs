using CADability.GeoObject;
using ShapeIt;
using System;
using System.Collections.Generic;
using System.Linq;

namespace CADability.Tests
{
    /// <summary>
    /// Changing the thickness of a part, see <see cref="ParametricsOffsetAction"/>. Terrassendach1 is the extrusion of a closed profile:
    /// two plane ends, each split into two coplanar faces, connected by two big arcs, with fillets in between. Everything is tangential.
    /// </summary>
    [TestClass]
    public class ParametricsOffsetTests
    {
        private const double Gauge = 93.8;
        private const double Height = 10;

        private static Shell LoadShell()
        {
            string file = System.IO.Path.Combine(AppContext.BaseDirectory, "Files", "CDB", "Terrassendach1.cdb.json");
            return Project.ReadFromFile(file).GetActiveModel().OfType<Solid>().Single().Shells[0];
        }

        private static bool FacesLeft(Face face) => face.Surface is PlaneSurface && face.Surface.GetNormal(GeoPoint2D.Origin).Normalized.x < -0.9;

        private static List<CylindricalSurface> Cylinders(Shell shell, bool big) =>
            shell.Faces.Select(f => f.Surface).OfType<CylindricalSurface>().Where(c => (c.RadiusX > 100) == big).ToList();

        /// <summary>
        /// The volume of the part for a given thickness, when the radii and the positions of the fillets in y are kept
        /// </summary>
        private static double ExpectedVolume(double thickness, double bigRadius, double filletRadius, double filletY)
        {
            double x = thickness / 2 - filletRadius;
            double a = Math.Asin(x / (bigRadius - filletRadius));
            double centerY = filletY - (bigRadius - filletRadius) * Math.Cos(a);
            double underArc = centerY * bigRadius * Math.Sin(a) + bigRadius * bigRadius / 2 * (a + Math.Sin(a) * Math.Cos(a));
            double underFillet = filletY * filletRadius * (1 - Math.Sin(a)) + filletRadius * filletRadius / 2 * (Math.PI / 2 - a - Math.Sin(a) * Math.Cos(a));
            return 4 * (underArc + underFillet) * Height;
        }

        [TestMethod]
        public void MergedFacesAreReplaced()
        {
            for (int i = 0; i < 2; i++)
            {
                Shell shell = LoadShell();
                Face touched = shell.Faces.Where(FacesLeft).ElementAt(i); // one of them will be merged into the other one
                Assert.AreEqual(Gauge, shell.GetGauge(touched, out HashSet<Face> front, out HashSet<Face> back), 1e-6);
                Assert.AreEqual(2, front.Count);
                Assert.AreEqual(2, back.Count);
                HashSet<Face> touchedSet = new HashSet<Face>() { touched };
                // a set, which only contains one of the two faces, must not become empty
                shell.CombineConnectedFacesAndUpdate(front, back, touchedSet);
                Assert.AreEqual(10, shell.Faces.Length);
                foreach (HashSet<Face> set in new[] { front, back, touchedSet })
                {
                    Assert.AreEqual(1, set.Count);
                    Assert.IsTrue(shell.Faces.Contains(set.Single()));
                }
                Assert.AreSame(front.Single(), touchedSet.Single());
            }
        }

        [TestMethod]
        public void ActionKeepsFacesOfTheShell()
        {
            Shell shell = LoadShell();
            Face touched = shell.Faces.First(FacesLeft);
            double thickness = shell.GetGauge(touched, out HashSet<Face> front, out HashSet<Face> back);
            _ = new ParametricsOffsetAction(front, back, null, touched, touched.Vertices[0].Position, thickness);
            Assert.IsTrue(front.Concat(back).All(f => shell.Faces.Contains(f)));
            _ = new Parametric(shell); // must not remove any of the faces
            Assert.IsTrue(front.Concat(back).All(f => shell.Faces.Contains(f)));
        }

        [DataTestMethod]
        [DataRow(100.0)]
        [DataRow(90.0)]
        [DataRow(94.0)]
        [DataRow(200.0)]
        [DataRow(20.0)]
        public void ThicknessBetweenTangentialArcs(double thickness)
        {
            for (int mode = 0; mode < 3; mode++)
            {
                foreach (bool moveConnected in new[] { false, true })
                {
                    string info = $"thickness {thickness}, mode {mode}, moveConnected {moveConnected}";
                    Shell shell = LoadShell();
                    Face touched = shell.Faces.First(FacesLeft);
                    double gauge = shell.GetGauge(touched, out HashSet<Face> front, out HashSet<Face> back);
                    shell.CombineConnectedFacesAndUpdate(front, back);
                    double bigRadius = Cylinders(shell, true)[0].RadiusX;
                    CylindricalSurface fillet = Cylinders(shell, false)[0];
                    // the same distribution of the movement as in ParametricsOffsetAction: forward, symmetric, backward
                    GeoVector offset = (thickness - gauge) * front.First().Surface.GetNormal(GeoPoint2D.Origin).Normalized;
                    Dictionary<Face, GeoVector> toMove = new Dictionary<Face, GeoVector>();
                    foreach (Face face in front) toMove[face] = mode / 2.0 * offset;
                    foreach (Face face in back) toMove[face] = (mode / 2.0 - 1) * offset;
                    Parametric parametric = new Parametric(shell);
                    parametric.MoveFaces(toMove, offset, moveConnected);
                    Assert.IsTrue(parametric.Apply(), info);
                    Shell result = parametric.Result();
                    Assert.IsNotNull(result, info);
                    Assert.AreEqual(0, result.OpenEdgesExceptPoles.Length, info);
                    Assert.IsTrue(Cylinders(result, true).All(c => Math.Abs(c.RadiusX - bigRadius) < 1e-9), info);
                    Assert.AreEqual(2, Cylinders(result, true).Count, info);
                    parametric.GetDictionaries(out _, out Dictionary<Edge, Edge> edges, out _);
                    foreach (KeyValuePair<Edge, Edge> pair in edges)
                    {
                        Assert.AreEqual(pair.Key.IsTangentialEdge(), pair.Value.IsTangentialEdge(), info);
                    }
                    double expected = ExpectedVolume(thickness, bigRadius, fillet.RadiusX, Math.Abs(fillet.Location.y));
                    Assert.AreEqual(expected, Solid.MakeSolid(result).Volume(0.001), 1e-4 * expected, info);
                }
            }
        }
    }
}
