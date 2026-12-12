using CADability.Attribute;
using CADability.GeoObject;
using ShapeIt;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;

namespace CADability.Tests
{
    /// <summary>
    /// A single click selects only what is visible from the current view: a free curve hidden behind a solid
    /// must not be selected, independent of the zoom factor.
    /// </summary>
    [TestClass]
    public class PickDepthFilterTests
    {
        private const int WindowSize = 1000;
        private const int PickRadius = 5;

        /// <summary>
        /// A model with a 20x20x20 box (z from 0 to 20) and a free line parallel to the x-axis at height <paramref name="lineZ"/>.
        /// </summary>
        private static Model BoxAndLine(double lineZ, out Line line)
        {
            Model model = new Model();
            model.Add(Make3D.MakeBox(new GeoPoint(-10, -10, 0), 20 * GeoVector.XAxis, 20 * GeoVector.YAxis, 20 * GeoVector.ZAxis));
            line = Line.TwoPoints(new GeoPoint(-30, 0, lineZ), new GeoPoint(30, 0, lineZ));
            model.Add(line);
            return model;
        }

        /// <summary>
        /// A view from above, showing a square of <paramref name="viewWidth"/> world units in the window, and
        /// a single click at the world position (<paramref name="x"/>, 0).
        /// </summary>
        private static GeoObjectList ClickFromAbove(Model model, double viewWidth, double x)
        {
            Projection projection = new Projection(-GeoVector.ZAxis, GeoVector.YAxis);
            projection.SetPlacement(new Substitutes.Rectangle(0, 0, WindowSize, WindowSize),
                new BoundingRect(-viewWidth / 2, -viewWidth / 2, viewWidth / 2, viewWidth / 2));
            // the view sets the model extent to the projection, which determines the depth range of the pick area
            typeof(Projection).GetMethod("SetExtent", BindingFlags.NonPublic | BindingFlags.Instance)!.Invoke(projection, new object[] { model.Extent });
            int px = (int)System.Math.Round(WindowSize / 2 + x * WindowSize / viewWidth);
            int py = WindowSize / 2;
            Projection.PickArea pickArea = projection.GetPickSpace(new Substitutes.Rectangle(px - PickRadius, py - PickRadius, 2 * PickRadius, 2 * PickRadius));
            return PickDepthFilter.ObjectsUnderCursor(model, pickArea, new HashSet<Layer>(), multiple: false, onlyInside: false);
        }

        [TestMethod]
        [DataRow(200.0)]
        [DataRow(1000.0)]
        [DataRow(5000.0)]
        public void CurveBehindSolid_IsNotPicked(double viewWidth)
        {
            Model model = BoxAndLine(-50, out Line line);
            GeoObjectList picked = ClickFromAbove(model, viewWidth, 0.0);
            Assert.IsTrue(picked.OfType<Face>().Any(), "the top face of the box should be picked");
            Assert.IsFalse(picked.Contains(line), "the line hidden behind the box must not be picked");
        }

        [TestMethod]
        [DataRow(200.0)]
        [DataRow(1000.0)]
        [DataRow(5000.0)]
        public void CurveInFrontOfSolid_IsPicked(double viewWidth)
        {
            Model model = BoxAndLine(50, out Line line);
            GeoObjectList picked = ClickFromAbove(model, viewWidth, 0.0);
            Assert.IsTrue(picked.Contains(line), "the line in front of the box should be picked");
        }

        /// <summary>
        /// A helix with radius 5 around the z-axis, from z = <paramref name="z0"/> to z0 + 4 (two turns with pitch 2).
        /// Helical curves have no own Position and use the tetrahedron hull of <see cref="GeneralCurve"/>.
        /// </summary>
        private static HelicalCurve Helix(double z0)
        {
            return HelicalCurve.FromAxisStartPoint(new GeoPoint(0, 0, z0), GeoVector.ZAxis, new GeoPoint(5, 0, z0), 2.0, 2.0);
        }

        [TestMethod]
        public void HelixPosition_IsDepthAlongTheBeam()
        {
            HelicalCurve helix = Helix(0.0);
            // looking down at (5, 0): the closest point of the helix is the top end at z = 4
            double fromAbove = (helix as IGeoObject).Position(new GeoPoint(5, 0, 100), -GeoVector.ZAxis, 1e-3);
            Assert.AreEqual(96.0, fromAbove, 1e-2);
            // looking up at (5, 0): the closest point of the helix is the start point at z = 0
            double fromBelow = (helix as IGeoObject).Position(new GeoPoint(5, 0, -100), GeoVector.ZAxis, 1e-3);
            Assert.AreEqual(100.0, fromBelow, 1e-2);
        }

        [TestMethod]
        [DataRow(200.0)]
        [DataRow(1000.0)]
        public void HelixBehindSolid_IsNotPicked(double viewWidth)
        {
            Model model = new Model();
            model.Add(Make3D.MakeBox(new GeoPoint(-10, -10, 0), 20 * GeoVector.XAxis, 20 * GeoVector.YAxis, 20 * GeoVector.ZAxis));
            HelicalCurve helix = Helix(-60.0);
            model.Add(helix);
            GeoObjectList picked = ClickFromAbove(model, viewWidth, 5.0);
            Assert.IsTrue(picked.OfType<Face>().Any(), "the top face of the box should be picked");
            Assert.IsFalse(picked.Contains(helix), "the helix hidden behind the box must not be picked");
        }

        [TestMethod]
        [DataRow(200.0)]
        [DataRow(1000.0)]
        public void EdgeOfFrontFace_IsPicked(double viewWidth)
        {
            Model model = BoxAndLine(-50, out Line line);
            GeoObjectList picked = ClickFromAbove(model, viewWidth, 10.0); // on the right edge of the top face
            Assert.IsTrue(picked.Any(go => go.Owner is Edge), "the edge of the visible top face should be picked");
            Assert.IsFalse(picked.Contains(line), "the line hidden behind the box must not be picked");
        }
    }
}
