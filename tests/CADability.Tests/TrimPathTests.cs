using CADability.GeoObject;
using System;
using System.Linq;
using Path = CADability.GeoObject.Path;

namespace CADability.Tests
{
    /// <summary>
    /// The geometry behind trimming a path: the position under the cursor and the splitting of closed paths
    /// </summary>
    [TestClass]
    public class TrimPathTests
    {
        private static Axis BeamAt(double x, double y) => new Axis(new GeoPoint(x, y, 100), -GeoVector.ZAxis);

        private static void AssertPick(ICurve curve, double x, double y)
        {
            Assert.IsTrue(Curves.MinDist(BeamAt(x, y), curve, out double par, out _, out double distance));
            Assert.AreEqual(0.0, distance, 1e-6);
            Assert.AreEqual(0.0, curve.PointAt(par) | new GeoPoint(x, y), 1e-6);
        }

        /// <summary>
        /// TrimBug: the pick in the middle of the lower line was located left of both intersections with the rectangle,
        /// so trimming removed the whole left part of the path.
        /// </summary>
        [TestMethod]
        public void PickOnNestedPathLiesBetweenTheIntersections()
        {
            string file = System.IO.Path.Combine(AppContext.BaseDirectory, "Files", "CDB", "TrimBug.cdb.json");
            Model model = Project.ReadFromFile(file, "cdb").GetActiveModel();
            Path path = model.AllObjects.OfType<Path>().Single();
            Polyline rect = model.AllObjects.OfType<Polyline>().Single();
            Assert.IsTrue(path.Curves.Any(c => c is Path), "the file is expected to contain a nested path");

            Curves.Intersect(path, rect, out double[] onPath, out _, out GeoPoint[] points);
            double left = onPath[Array.FindIndex(points, p => p.y < 0 && p.x < 0)];
            double right = onPath[Array.FindIndex(points, p => p.y < 0 && p.x > 0)];
            foreach (double x in new[] { -4.5, -1.0, 0.0, 0.3, 4.5 })
            {
                AssertPick(path, x, -22.5);
                Curves.MinDist(BeamAt(x, -22.5), path, out double pick, out _, out _);
                Assert.IsTrue(left < pick && pick < right, $"pick at x={x}: {left} < {pick} < {right}");
            }

            // the two parts which remain, when the picked part is removed
            ICurve leftPart = (ICurve)path.Clone();
            leftPart.Trim(0.0, left);
            ICurve rightPart = (ICurve)path.Clone();
            rightPart.Trim(right, 1.0);
            double expected = 2 * 19 + 33 + 6 * Math.PI; // two horizontal lines, the vertical line and two quarter circles
            Assert.AreEqual(expected, leftPart.Length, 1e-6);
            Assert.AreEqual(expected, rightPart.Length, 1e-6);
        }

        [TestMethod]
        public void PickOnPolyline()
        {
            Polyline polyline = Polyline.Construct();
            polyline.SetPoints(new[] { new GeoPoint(0, 0), new GeoPoint(100, 0), new GeoPoint(100, 10), new GeoPoint(0, 10) }, true);
            AssertPick(polyline, 51.3, 0);
            AssertPick(polyline, 100, 7.1);
            AssertPick(polyline, 0, 3.3); // on the closing segment
        }

        [TestMethod]
        public void SplittingClosedPathDoesNotNest()
        {
            GeoPoint[] p = { new GeoPoint(0, 0), new GeoPoint(60, 0), new GeoPoint(60, 40), new GeoPoint(0, 40) };
            Path path = Path.Construct();
            path.Set(Enumerable.Range(0, 4).Select(i => (ICurve)Line.TwoPoints(p[i], p[(i + 1) % 4])).ToArray());

            ICurve[] parts = path.Split(0.3, 0.7);
            Assert.AreEqual(2, parts.Length);
            Assert.IsFalse(parts.SelectMany(c => c.SubCurves).Any(c => c.IsComposed), "nested path");
            Assert.AreEqual(path.Length, parts.Sum(c => c.Length), 1e-9);
            Assert.AreEqual(0.0, parts[0].EndPoint | parts[1].StartPoint, 1e-9);
            Assert.AreEqual(0.0, parts[1].EndPoint | parts[0].StartPoint, 1e-9);
            Assert.AreEqual(4, path.CurveCount);
        }
    }
}
