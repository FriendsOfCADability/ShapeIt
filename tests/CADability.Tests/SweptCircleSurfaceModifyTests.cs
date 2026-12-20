using CADability.GeoObject;
using ShapeIt;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json;

namespace CADability.Tests
{
    /// <summary>
    /// Modifying a <see cref="SweptCircleSurface"/> (the surface of a fillet) must keep the uv parametrization: the 2d
    /// curves of the edges are not recalculated. Clone and GetModified used to recalculate the normal which orients the
    /// circles from the spine, and a reflection reversed the sense of rotation of the circles: rotated or reflected
    /// solids with fillets became inconsistent.
    /// </summary>
    [TestClass]
    public class SweptCircleSurfaceModifyTests
    {
        private static IEnumerable<(string name, ModOp m)> Modifications()
        {
            yield return ("rotate", ModOp.Rotate(new GeoVector(1, 2, 3), new SweepAngle(0.6)));
            yield return ("rotate 180", ModOp.Rotate(GeoVector.XAxis, SweepAngle.Opposite));
            yield return ("reflect", ModOp.ReflectPlane(new Plane(new GeoPoint(1, 2, 3), new GeoVector(1, 2, -1))));
            yield return ("scale", ModOp.Scale(new GeoPoint(1, 2, 3), 2.0));
            yield return ("point reflection", ModOp.Scale(GeoPoint.Origin, -1.3));
        }

        private static void AssertSamePoints(SweptCircleSurface original, ISurface modified, ModOp m, string what)
        {
            double maxDist = 0.0;
            for (int i = 0; i <= 10; ++i)
            {
                for (int j = 0; j <= 10; ++j)
                {
                    GeoPoint2D uv = new GeoPoint2D(i / 10.0, 2.0 * Math.PI * j / 10.0);
                    maxDist = Math.Max(maxDist, (m * original.PointAt(uv)) | modified.PointAt(uv));
                }
            }
            Assert.IsTrue(maxDist < 1e-9, $"{what}: points moved in uv by {maxDist}");
        }

        [TestMethod]
        public void ModifyCloneAndGetModifiedKeepTheParametrization()
        {
            Ellipse spine = Ellipse.Construct();
            spine.SetEllipseCenterAxis(new GeoPoint(5, -3, 2), new GeoVector(30, 0, 10), new GeoVector(0, 20, 0));
            SweptCircleSurface surface = new SweptCircleSurface(spine, -3.0);
            foreach ((string name, ModOp m) in Modifications())
            {
                AssertSamePoints(surface, surface.GetModified(m), m, name + " GetModified");
                ISurface modified = surface.Clone();
                modified.Modify(m);
                AssertSamePoints(surface, modified, m, name + " Modify");
                AssertSamePoints(surface, modified.Clone(), m, name + " Clone after Modify");
            }
        }

        [TestMethod]
        public void ModifiedSolidWithFilletStaysConsistent()
        {
            // a vertical cylinder united with a tilted one, the concave intersection edges filleted (FilletComplexShapes)
            string[] calls =
            {
                "solid.cylinder|{\"name\":\"v\",\"start\":[0,0,0],\"end\":[0,0,70],\"radius\":25}",
                "solid.cylinder|{\"name\":\"t\",\"start\":[20,10,5],\"end\":[20,-12,75],\"radius\":20}",
                "solid.boolean|{\"op\":\"union\",\"a\":\"v\",\"b\":\"t\",\"name\":\"u\",\"rebind\":false}",
                "workspace.select|{\"name\":\"e\",\"selector\":{\"query\":{\"target\":\"edges\",\"from\":\"u\",\"filter\":{\"isConvex\":false,\"notOnFace\":{\"query\":{\"target\":\"faces\",\"from\":\"u\",\"filter\":{\"surfaceType\":\"planar\"}}}}}}}",
                "feature.fillet|{\"solid\":\"u\",\"edges\":\"e\",\"radius\":4,\"name\":\"f\",\"rebind\":false}",
            };
            MCPServer server = new MCPServer(null!, Project.CreateSimpleProject()) { SuppressDialogs = true };
            foreach (string call in calls)
            {
                string[] parts = call.Split('|');
                using JsonDocument doc = JsonDocument.Parse(parts[1]);
                server.ProcessMethod(parts[0], 1, doc.RootElement.Clone());
            }
            object item = server.namedItems["f"];
            Solid solid = item as Solid ?? ((System.Collections.IEnumerable)item).OfType<Solid>().First();
            Assert.IsTrue(solid.Shells[0].Faces.Any(f => f.Surface is SweptCircleSurface), "no fillet surface");
            double precision = 1e-5 * solid.GetExtent(0).Size;
            double volume = solid.Volume(precision);
            foreach ((string name, ModOp m) in Modifications())
            {
                Solid modified = (Solid)solid.Clone();
                modified.Modify(m);
                Shell shell = modified.Shells[0];
                Assert.IsTrue(shell.CheckConsistency(), name + ": inconsistent");
                Assert.AreEqual(0, shell.OpenEdgesExceptPoles.Length, name + ": open edges");
                double expected = Math.Abs(m.Determinant) * volume;
                Assert.AreEqual(expected, modified.Volume(precision * m.Factor), 1e-6 * expected, name + ": volume");
            }
        }
    }
}
