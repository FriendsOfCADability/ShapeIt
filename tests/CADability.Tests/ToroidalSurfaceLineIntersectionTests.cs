using CADability.GeoObject;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using System;
using System.Collections.Generic;
using System.Linq;

namespace CADability.Tests
{
    /// <summary>
    /// Tests for <see cref="ToroidalSurface.GetLineIntersection(GeoPoint, GeoVector)"/> with a start point far away from the
    /// torus, as it is used for the beam under the mouse cursor. With a small major radius most of the intersection points
    /// were lost, because the distance is measured in units of the major radius and enters the polynomial with the 4th power.
    /// </summary>
    [TestClass]
    public class ToroidalSurfaceLineIntersectionTests
    {
        private static ToroidalSurface MakeTorus(double majorRadius, double minorRadius)
        {
            ModOp rot = ModOp.Rotate(new GeoVector(1, 2, 3).Normalized, SweepAngle.Deg(37));
            return new ToroidalSurface(new GeoPoint(-49, 0.5, 93), rot * GeoVector.XAxis, rot * GeoVector.YAxis, rot * GeoVector.ZAxis,
                majorRadius, minorRadius);
        }

        /// <summary>
        /// General directions and the special ones of the torus: parallel to the axis and in the equatorial plane
        /// </summary>
        private static IEnumerable<GeoVector> Directions(ToroidalSurface torus)
        {
            yield return new GeoVector(1, 0.7, -0.4).Normalized;
            yield return new GeoVector(-0.2, 0.3, 1).Normalized;
            yield return GeoVector.XAxis;
            yield return torus.ZAxis.Normalized;
            yield return torus.XAxis.Normalized;
        }

        [DataTestMethod]
        [DataRow(0.25, 1.5)] // almost a sphere, from WandLampe3
        [DataRow(15.8, 0.5)]
        [DataRow(30.0, 10.0)]
        [DataRow(10.0, 20.0)]
        public void IntersectionIsIndependentOfTheStartPoint(double majorRadius, double minorRadius)
        {
            ToroidalSurface torus = MakeTorus(majorRadius, minorRadius);
            int tested = 0, notFoundNearby = 0, lostFarAway = 0;
            foreach (GeoVector dir in Directions(torus))
            {
                for (int i = 0; i < 24; i++)
                {
                    for (int j = 0; j < 24; j++)
                    {
                        GeoPoint2D uv = new GeoPoint2D((i + 0.3) * 2 * Math.PI / 24, (j + 0.3) * 2 * Math.PI / 24);
                        GeoPoint onTorus = torus.PointAt(uv);
                        // where the beam only grazes the surface the position is not well defined
                        if (Math.Abs(torus.GetNormal(uv).Normalized * dir) < 0.05) continue;
                        bool Found(double distance) => torus.GetLineIntersection(onTorus - distance * dir, dir)
                            .Any(ip => (torus.PointAt(ip) | onTorus) < 1e-6);
                        tested++;
                        if (!Found(0.0)) notFoundNearby++;
                        else if (!new[] { 1.0, 50.0, 200.0, 450.0, 5000.0 }.All(Found)) lostFarAway++;
                    }
                }
            }
            Assert.AreEqual(0, lostFarAway, $"{lostFarAway} of {tested} intersection points lost with a start point far away");
            // the roots must be refined for the spindle torus with the radii 0.25 and 1.5, where some of them are close together
            Assert.AreEqual(0, notFoundNearby, $"{notFoundNearby} of {tested} intersection points not found");
        }

        [TestMethod]
        public void BeamThroughTheCenter()
        {
            ToroidalSurface torus = MakeTorus(30, 10);
            GeoVector dir = torus.XAxis.Normalized;
            foreach (double distance in new[] { 0.0, 100.0, 5000.0 })
            {
                double[] fromCenter = torus.GetLineIntersection(torus.Location - distance * dir, dir)
                    .Select(uv => (torus.PointAt(uv) - torus.Location) * dir).OrderBy(d => d).ToArray();
                Assert.AreEqual(4, fromCenter.Length);
                double[] expected = { -40, -20, 20, 40 };
                for (int i = 0; i < 4; i++) Assert.AreEqual(expected[i], fromCenter[i], 1e-6);
            }
        }

        [TestMethod]
        public void BeamBesideTheTorus_HasNoIntersection()
        {
            ToroidalSurface torus = MakeTorus(0.25, 1.5);
            GeoVector dir = new GeoVector(1, 0.7, -0.4).Normalized;
            GeoVector side = (dir ^ GeoVector.ZAxis).Normalized;
            Assert.AreEqual(0, torus.GetLineIntersection(torus.Location + 1.8 * side - 300 * dir, dir).Length);
        }
    }
}
