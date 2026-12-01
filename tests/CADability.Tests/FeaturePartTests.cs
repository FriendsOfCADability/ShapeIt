using CADability.GeoObject;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using ShapeIt;
using System;
using System.Collections.Generic;
using System.Linq;

namespace CADability.Tests
{
    /// <summary>
    /// Tests for <see cref="FeaturePart.Compute"/>: a feature is removed from its solid, moved and inserted again with
    /// boolean operations (a hole is filled and subtracted again, a boss is subtracted and united again).
    /// </summary>
    [TestClass]
    public class FeaturePartTests
    {
        /// <summary>
        /// Build the closed feature shell from the feature faces and the connection faces, as done in
        /// ModellingPropertyEntries.GetFeatureProperties.
        /// </summary>
        private static Shell MakeFeatureShell(IEnumerable<Face> featureFaces, List<Face> connection)
        {
            Dictionary<Edge, Edge> clonedEdges = new Dictionary<Edge, Edge>();
            Dictionary<Vertex, Vertex> clonedVertices = new Dictionary<Vertex, Vertex>();
            List<Face> ff = new List<Face>(featureFaces.Select(fc => fc.Clone(clonedEdges, clonedVertices)));
            foreach (Face fc in connection) fc.ReverseOrientation();
            ff.AddRange(connection.Select(fc => fc.Clone() as Face));
            BoundingBox ext = BoundingBox.EmptyBoundingBox;
            ext.MinMax(ff);
            Shell.ConnectFaces(ff.ToArray(), Math.Max(Precision.eps, ext.Size * 1e-6));
            Shell feature = Shell.FromFaces(ff.ToArray());
            feature.AssertOutwardOrientation();
            return feature;
        }

        private static FeaturePart FeatureFromCircularEdges(Solid solid, Func<Ellipse, bool> selectEdge, out bool isGap)
        {
            Shell shell = solid.Shells[0];
            List<Edge> loopEdges = shell.Edges.Where(e => e.Curve3D is Ellipse elli && selectEdge(elli)).ToList();
            Assert.IsTrue(loopEdges.Count > 0, "no loop edges found");
            Assert.IsTrue(shell.FeatureFromLoops(loopEdges, out IEnumerable<Face> featureFaces, out List<Face> connection, out isGap), "no feature found");
            Shell feature = MakeFeatureShell(featureFaces, connection);
            return new FeaturePart(shell, featureFaces, feature, isGap);
        }

        /// <summary>
        /// The x position of the axis of the (single) cylindrical face with radius <paramref name="radius"/>.
        /// </summary>
        private static double CylinderAxisX(Solid solid, double radius)
        {
            Face[] cylFaces = solid.Shells[0].Faces.Where(f => f.Surface is ICylinder c && Math.Abs(c.Radius - radius) < 1e-6).ToArray();
            Assert.IsTrue(cylFaces.Length > 0, "no cylindrical face");
            return (cylFaces[0].Surface as ICylinder).Axis.Location.x;
        }

        [TestMethod]
        public void ThroughHole_IsMoved()
        {
            Solid box = Make3D.MakeBox(GeoPoint.Origin, 20 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis);
            Solid cylinder = Make3D.MakeCylinder(new GeoPoint(5, 5, -1), GeoVector.XAxis, 12 * GeoVector.ZAxis);
            Solid[] withHole = Solid.Subtract(box, cylinder);
            Assert.AreEqual(1, withHole.Length);
            Solid solid = withHole[0];
            double volume = solid.Volume(1e-6);

            FeaturePart part = FeatureFromCircularEdges(solid, elli => true, out bool isGap); // both rims of the hole
            Assert.IsTrue(isGap, "a hole is a gap");
            Assert.IsTrue(part.IsPartOf(solid.Shells[0].Faces.First(f => f.Surface is ICylinder)));

            Solid[] res = part.Compute(new GeoVector(5, 0, 0));
            Assert.IsNotNull(res, "boolean operation failed");
            Assert.AreEqual(1, res.Length);
            Assert.AreEqual(volume, res[0].Volume(1e-6), 1e-3);
            Assert.AreEqual(10.0, CylinderAxisX(res[0], 1.0), 1e-6);
        }

        [TestMethod]
        public void Boss_IsMoved()
        {
            Solid box = Make3D.MakeBox(GeoPoint.Origin, 20 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis);
            Solid boss = Make3D.MakeCylinder(new GeoPoint(5, 5, 10), GeoVector.XAxis, 3 * GeoVector.ZAxis);
            Solid solid = Solid.Unite(box, boss);
            Assert.IsNotNull(solid);
            double volume = solid.Volume(1e-6);

            // the circular edges where the boss stands on the box
            FeaturePart part = FeatureFromCircularEdges(solid, elli => Math.Abs(elli.Center.z - 10) < 1e-6, out bool isGap);
            Assert.IsFalse(isGap, "a boss is not a gap");

            Solid[] res = part.Compute(new GeoVector(5, 0, 0));
            Assert.IsNotNull(res, "boolean operation failed");
            Assert.AreEqual(1, res.Length);
            Assert.AreEqual(volume, res[0].Volume(1e-6), 1e-3);
            Assert.AreEqual(10.0, CylinderAxisX(res[0], 1.0), 1e-6);
        }
    }
}
