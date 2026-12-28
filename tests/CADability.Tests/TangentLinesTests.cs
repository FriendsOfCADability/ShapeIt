using System;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using CADability.Curve2D;
using CADability.GeoObject;

namespace CADability.Tests
{
	[TestClass]
	public class TangentLinesTests
	{
		const double Tolerance = 1e-6;

		[TestMethod]
		public void TangentLines_Circles_ReturnsFourTangents()
		{
			// Arrange
			var circle1 = new Circle2D(new GeoPoint2D(0, 0), 10);
			var circle2 = new Circle2D(new GeoPoint2D(30, 0), 5);

			// Act
			GeoPoint2D[] tangents = Curves2D.TangentLines(circle1, circle2);

			// Assert
			Assert.AreEqual(8, tangents.Length, "Should return 4 tangent lines (8 points total)");
		}


		[TestMethod]
		public void Tangents_TouchCirclePerimeters()
		{
			var circle1 = new Circle2D(new GeoPoint2D(0, 0), 10);
			var circle2 = new Circle2D(new GeoPoint2D(30, 0), 5);

			var tangents = Curves2D.TangentLines(circle1, circle2);

			for (int i = 0; i < tangents.Length; i += 2)
			{
				var p1 = tangents[i];
				var p2 = tangents[i + 1];

				double d1 = (p1 | circle1.Center);
				double d2 = (p2 | circle2.Center);

				Assert.IsTrue(Math.Abs(d1 - circle1.Radius) < Tolerance, $"Tangents[{i}] not on circle1");
				Assert.IsTrue(Math.Abs(d2 - circle2.Radius) < Tolerance, $"Tangents[{i + 1}] not on circle2");
			}
		}

		[TestMethod]
		public void Tangents_AreGeometricallyDistinct()
		{
			var circle1 = new Circle2D(new GeoPoint2D(0, 0), 10);
			var circle2 = new Circle2D(new GeoPoint2D(30, 0), 5);

			var tangents = Curves2D.TangentLines(circle1, circle2);

			Assert.AreEqual(8, tangents.Length, "Expected 4 tangent lines (8 points)");

			// Compute Y midpoint of each tangent line
			double[] midY = new double[4];
			for (int i = 0; i < 8; i += 2)
			{
				midY[i / 2] = (tangents[i].y + tangents[i + 1].y) / 2.0;
			}

			// Check that not all midpoints are the same (i.e. the lines are distinct)
			bool allSame = true;
			for (int i = 1; i < midY.Length; i++)
			{
				if (Math.Abs(midY[i] - midY[0]) > 1e-6)
				{
					allSame = false;
					break;
				}
			}

			Assert.IsFalse(allSame, "Tangents should be geometrically distinct (not all midpoints equal)");
		}

		[TestMethod]
		public void NoTangents_WhenCirclesAreNested()
		{
			var circle1 = new Circle2D(new GeoPoint2D(0, 0), 10);
			var circle2 = new Circle2D(new GeoPoint2D(0, 0), 5);

			var tangents = Curves2D.TangentLines(circle1, circle2);

			Assert.AreEqual(0, tangents.Length, "No tangents should exist between concentric circles.");
		}

		/// <summary>
		/// The lines must be perpendicular to the radii at both ends. Points which are merely on the circles are not sufficient.
		/// </summary>
		[DataTestMethod]
		[DataRow(0.0, 0.0, 10.0, 30.0, 0.0, 5.0, 4)]
		[DataRow(0.0, 0.0, 5.0, 30.0, 0.0, 10.0, 4)]
		[DataRow(3.0, -7.0, 12.0, -20.0, 25.0, 4.0, 4)]
		[DataRow(3.0, -7.0, 8.0, -20.0, 25.0, 8.0, 4)]
		[DataRow(0.0, 0.0, 10.0, 8.0, 6.0, 5.0, 2)] // intersecting circles: only the outer tangents
		public void Tangents_ArePerpendicularToRadii(double x1, double y1, double r1, double x2, double y2, double r2, int count)
		{
			var circle1 = new Circle2D(new GeoPoint2D(x1, y1), r1);
			var circle2 = new Circle2D(new GeoPoint2D(x2, y2), r2);

			var tangents = Curves2D.TangentLines(circle1, circle2);

			Assert.AreEqual(2 * count, tangents.Length);
			for (int i = 0; i < tangents.Length; i += 2)
			{
				GeoVector2D dir = tangents[i + 1] - tangents[i];
				Assert.AreEqual(r1, tangents[i] | circle1.Center, Tolerance);
				Assert.AreEqual(r2, tangents[i + 1] | circle2.Center, Tolerance);
				Assert.AreEqual(0.0, dir * (tangents[i] - circle1.Center), Tolerance, $"line {i / 2} not tangential to circle1");
				Assert.AreEqual(0.0, dir * (tangents[i + 1] - circle2.Center), Tolerance, $"line {i / 2} not tangential to circle2");
				// the outer tangents come first, they have both centers on the same side
				bool outer = Geometry.OnSameSide(circle1.Center, circle2.Center, tangents[i], tangents[i + 1]);
				Assert.AreEqual(i < 4, outer, $"line {i / 2}: unexpected order of outer and inner tangents");
				for (int j = 0; j < i; j += 2)
				{
					Assert.IsTrue((tangents[i] | tangents[j]) > Tolerance, "solutions must be distinct");
				}
			}
		}
	}
}
