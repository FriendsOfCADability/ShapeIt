using CADability.GeoObject;
using ShapeIt;
using System;
using System.Collections.Generic;
using System.Linq;

namespace CADability.Tests
{
    /// <summary>
    /// Changing the radius of several unconnected cylindrical faces at once, see <see cref="ParametricsRadiusAction"/>
    /// </summary>
    [TestClass]
    public class CommonRadiusTests
    {
        private static Solid Box() => Make3D.MakeBox(GeoPoint.Origin, 100 * GeoVector.XAxis, 50 * GeoVector.YAxis, 10 * GeoVector.ZAxis);

        private static Solid Cylinder(double x, double y, double radius, double z, double height) =>
            Make3D.MakeCylinder(new GeoPoint(x, y, z), radius * GeoVector.XAxis, height * GeoVector.ZAxis);

        private static Solid PlateWithHoles(params (double x, double y, double radius)[] holes)
        {
            Solid res = Box();
            foreach ((double x, double y, double radius) in holes)
            {
                res = Make3D.Difference(res, Cylinder(x, y, radius, -5, 20)).Single();
            }
            return res;
        }

        private static List<Face> Cylinders(Shell shell) => shell.Faces.Where(f => f.Surface is ICylinder).ToList();

        private static Shell? Modify(Shell shell, IEnumerable<Face> faces, double radius)
        {
            Parametric parametric = new Parametric(shell);
            if (!parametric.ModifyRadius(faces, radius) || !parametric.Apply()) return null;
            return parametric.Result();
        }

        [TestMethod]
        public void UnconnectedHolesChangeTogether()
        {
            Shell shell = PlateWithHoles((20, 25, 5), (50, 25, 5), (80, 25, 5)).Shells[0];
            List<Face> cylinders = Cylinders(shell);
            Assert.IsTrue(cylinders.Count >= 3);
            Assert.IsTrue(ParametricsRadiusAction.HaveCommonRadius(cylinders, out bool areFillets));
            Assert.IsFalse(areFillets);
            foreach (double radius in new double[] { 3, 8 })
            {
                Shell? result = Modify(shell, cylinders, radius);
                Assert.IsNotNull(result, $"radius {radius}");
                Assert.IsTrue(Cylinders(result).All(f => Math.Abs(((ICylinder)f.Surface).Radius - radius) < 1e-9));
                Assert.AreEqual(0, result.OpenEdgesExceptPoles.Length);
                double expected = 50000 - 3 * Math.PI * radius * radius * 10;
                Assert.AreEqual(expected, Solid.MakeSolid(result).Volume(0.001), 1e-3 * expected);
            }
        }

        [TestMethod]
        public void OnlyTheSelectedHolesChange()
        {
            Shell shell = PlateWithHoles((20, 25, 5), (50, 25, 5), (80, 25, 5)).Shells[0];
            List<Face> selected = Cylinders(shell).Where(f => Math.Abs(((ICylinder)f.Surface).Axis.Location.x - 50) > 1).ToList();
            Shell? result = Modify(shell, selected, 7);
            Assert.IsNotNull(result);
            foreach (Face face in Cylinders(result))
            {
                ICylinder cylinder = (ICylinder)face.Surface;
                Assert.AreEqual(Math.Abs(cylinder.Axis.Location.x - 50) > 1 ? 7.0 : 5.0, cylinder.Radius, 1e-9);
            }
        }

        [TestMethod]
        public void DifferentRadiiHaveNothingInCommon()
        {
            Shell shell = PlateWithHoles((20, 25, 5), (50, 25, 6)).Shells[0];
            Assert.IsFalse(ParametricsRadiusAction.HaveCommonRadius(Cylinders(shell), out _));
            Assert.IsFalse(ParametricsRadiusAction.HaveCommonRadius(shell.Faces, out _));
        }

        [TestMethod]
        public void HoleAndBossHaveNothingInCommon()
        {
            Solid solid = Make3D.Union(PlateWithHoles((20, 25, 5)), Cylinder(70, 25, 5, 5, 20));
            List<Face> cylinders = Cylinders(solid.Shells[0]);
            Assert.IsTrue(cylinders.Count >= 2);
            Assert.IsFalse(ParametricsRadiusAction.HaveCommonRadius(cylinders, out _));
            foreach (IGrouping<bool, Face> sameSide in cylinders.GroupBy(f => ((ICylinder)f.Surface).Axis.Location.x > 45))
            {
                Assert.IsTrue(ParametricsRadiusAction.HaveCommonRadius(sameSide, out _));
            }
        }

        [TestMethod]
        public void UnconnectedFilletsChangeTogether()
        {
            Solid box = Box();
            Edge[] vertical = box.Shells[0].Edges.Where(e => Precision.SameDirection(e.Curve3D.StartDirection, GeoVector.ZAxis, false)).ToArray();
            Assert.AreEqual(4, vertical.Length);
            Shell? shell = box.Shells[0].RoundEdges(vertical, 4);
            Assert.IsNotNull(shell);
            List<Face> fillets = Cylinders(shell);
            Assert.AreEqual(4, fillets.Count);
            Assert.IsTrue(ParametricsRadiusAction.HaveCommonRadius(fillets, out bool areFillets));
            Assert.IsTrue(areFillets);
            Parametric parametric = new Parametric(shell);
            Assert.IsTrue(parametric.ModifyFilletRadius(fillets.ToArray(), 7));
            Assert.IsTrue(parametric.Apply());
            Shell result = parametric.Result();
            Assert.IsNotNull(result);
            Assert.IsTrue(Cylinders(result).All(f => Math.Abs(((ICylinder)f.Surface).Radius - 7) < 1e-9));
            double expected = 50000 - (4 - Math.PI) * 49 * 10;
            Assert.AreEqual(expected, Solid.MakeSolid(result).Volume(0.001), 1e-3 * expected);
        }
    }
}
