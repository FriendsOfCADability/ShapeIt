using CADability.GeoObject;
using System;
using System.Collections.Generic;
using System.Linq;
using Path = CADability.GeoObject.Path;

namespace CADability.Tests
{
    /// <summary>
    /// Modification of distances and radii in planar paths, see <see cref="ParametricPath"/>
    /// </summary>
    [TestClass]
    public class ParametricPathTests
    {
        // The curves of the T shape. The lower corners of the stem are rounded, the upper corners of the bar have coves.
        private const int BarBottomRight = 0, BarRight = 1, CoveRight = 2, Top = 3, CoveLeft = 4, BarLeft = 5, BarBottomLeft = 6,
            StemLeft = 7, RoundLeft = 8, Bottom = 9, RoundRight = 10, StemRight = 11;
        // The curves of the slotted hole with different radii
        private const int SmallArc = 0, Line1 = 1, BigArc = 2, Line2 = 3;

        private const double TotalHeight = 90.66901408450704 - 40.12323943661973;
        private const double BarThickness = 90.66901408450704 - 78.46830985915494;
        private const double StemWidth = 51.93661971830986 - 35.28169014084507;
        private const double BarWidth = 68.0105633802817 - 22.5;
        private const double SmallRadius = 7.514574374831979, BigRadius = 17.728452833493858;

        private static Path ReadPath(int curveCount, string name = "ParametricPath")
        {
            string file = System.IO.Path.Combine(AppContext.BaseDirectory, "Files", "CDB", name + ".cdb.json");
            return Project.ReadFromFile(file, "cdb").GetActiveModel().AllObjects.OfType<Path>().Single(p => p.CurveCount == curveCount);
        }
        private static Path TShape() => ReadPath(12);
        private static Path Slot() => ReadPath(4);

        private static Path MakePath(params ICurve[] curves)
        {
            Path path = Path.Construct();
            path.Set(curves);
            return path;
        }
        private static Line MakeLine(double x1, double y1, double x2, double y2) => Line.TwoPoints(new GeoPoint(x1, y1), new GeoPoint(x2, y2));
        private static Ellipse MakeArc(double x, double y, double radius, double startDeg, double sweepDeg)
        {
            Ellipse arc = Ellipse.Construct();
            arc.SetArcPlaneCenterRadiusAngles(Plane.XYPlane, new GeoPoint(x, y), radius, startDeg * Math.PI / 180, sweepDeg * Math.PI / 180);
            return arc;
        }

        private static double Radius(Path path, int i) => ((Ellipse)path.Curve(i)).MajorRadius;
        private static GeoPoint Center(Path path, int i) => ((Ellipse)path.Curve(i)).Center;

        /// <summary>
        /// The result is connected and has the same tangential connections and right angles as the original
        /// </summary>
        private static ParametricPath AssertSound(Path original, Path? result)
        {
            Assert.IsNotNull(result, "the modification failed");
            Assert.AreEqual(original.CurveCount, result.CurveCount);
            Assert.AreEqual(original.IsClosed, result.IsClosed);
            for (int i = 0; i < original.CurveCount; i++)
            {
                Assert.AreEqual(original.Curve(i).GetType(), result.Curve(i).GetType());
                if (i == original.CurveCount - 1 && !original.IsClosed) break;
                int j = (i + 1) % original.CurveCount;
                Assert.IsTrue((result.Curve(i).EndPoint | result.Curve(j).StartPoint) < 1e-9, $"gap after curve {i}");
                double before = original.Curve(i).EndDirection.Normalized * original.Curve(j).StartDirection.Normalized;
                double after = result.Curve(i).EndDirection.Normalized * result.Curve(j).StartDirection.Normalized;
                if (Math.Abs(before) < 1e-6) Assert.AreEqual(0.0, after, 1e-9, $"right angle after curve {i}");
                if (Math.Abs(before) > 1 - 1e-9)
                {
                    GeoVector cross = result.Curve(i).EndDirection.Normalized ^ result.Curve(j).StartDirection.Normalized;
                    Assert.AreEqual(0.0, cross.Length, 1e-8, $"tangential connection after curve {i}");
                    Assert.AreEqual(Math.Sign(before), Math.Sign(after));
                }
            }
            return ParametricPath.Create(result);
        }

        private static void AssertUnchanged(Path original, Path result, params int[] curves)
        {
            foreach (int i in curves)
            {
                Assert.IsTrue((original.Curve(i).StartPoint | result.Curve(i).StartPoint) < 1e-9, $"start point of curve {i}");
                Assert.IsTrue((original.Curve(i).EndPoint | result.Curve(i).EndPoint) < 1e-9, $"end point of curve {i}");
            }
        }

        [TestMethod]
        public void TShapeIsAnalyzed()
        {
            ParametricPath pp = ParametricPath.Create(TShape());
            Assert.AreEqual(ParametricPath.Joint.Perpendicular, pp.GetJoint(BarRight)); // the cove
            Assert.AreEqual(ParametricPath.Joint.Perpendicular, pp.GetJoint(BarBottomLeft));
            Assert.AreEqual(ParametricPath.Joint.Tangential, pp.GetJoint(StemLeft));
            CollectionAssert.AreEqual(new[] { BarBottomLeft }, pp.GetAlignedLines(BarBottomRight).ToArray());
            Assert.AreEqual(TotalHeight, pp.GetDistance(Bottom, Top), 1e-9);
            Assert.AreEqual(StemWidth, pp.GetDistance(StemLeft, StemRight), 1e-9);
            Assert.AreEqual(BarWidth, pp.GetDistance(BarLeft, BarRight), 1e-9);
            Assert.IsTrue(double.IsNaN(pp.GetDistance(Bottom, StemLeft)));
            Assert.IsTrue(double.IsNaN(pp.GetDistance(BarBottomLeft, BarBottomRight)));
        }

        [TestMethod]
        public void StemWidth_changes()
        {
            Path path = TShape();
            foreach (double width in new[] { 7.0, 25.0 })
            {
                Path result = ParametricPath.Create(path).ModifyDistance(StemLeft, StemRight, width, ParametricPath.DistanceMode.Symmetric);
                ParametricPath check = AssertSound(path, result);
                Assert.AreEqual(width, check.GetDistance(StemLeft, StemRight), 1e-9);
                Assert.AreEqual(path.Curve(StemLeft).StartPoint.x + path.Curve(StemRight).StartPoint.x,
                    result.Curve(StemLeft).StartPoint.x + result.Curve(StemRight).StartPoint.x, 1e-9, "the center of the stem");
                Assert.AreEqual(3.0, Radius(result, RoundLeft), 1e-9);
                Assert.AreEqual(3.0, Radius(result, RoundRight), 1e-9);
                AssertUnchanged(path, result, BarRight, CoveRight, Top, CoveLeft, BarLeft);
            }
        }

        [TestMethod]
        public void StemWidth_moves_only_one_side()
        {
            Path path = TShape();
            Path result = ParametricPath.Create(path).ModifyDistance(StemLeft, StemRight, 20);
            Assert.AreEqual(20, AssertSound(path, result).GetDistance(StemLeft, StemRight), 1e-9);
            AssertUnchanged(path, result, StemLeft, RoundLeft, BarBottomLeft, BarRight, Top);
            result = ParametricPath.Create(path).ModifyDistance(StemLeft, StemRight, 20, ParametricPath.DistanceMode.MoveFirst);
            Assert.AreEqual(20, AssertSound(path, result).GetDistance(StemLeft, StemRight), 1e-9);
            AssertUnchanged(path, result, StemRight, RoundRight, BarBottomRight, BarLeft, Top);
        }

        [TestMethod]
        public void TotalHeight_changes_with_stem_or_bar()
        {
            Path path = TShape();
            // the bottom line moves, the bar is not affected
            Path result = ParametricPath.Create(path).ModifyDistance(Top, Bottom, 70);
            ParametricPath check = AssertSound(path, result);
            Assert.AreEqual(70, check.GetDistance(Top, Bottom), 1e-9);
            Assert.AreEqual(BarThickness, check.GetDistance(Top, BarBottomLeft), 1e-9);
            AssertUnchanged(path, result, BarRight, CoveRight, Top, CoveLeft, BarLeft, BarBottomLeft, BarBottomRight);
            // the top line moves, the bar gets thicker, the coves move with the top line
            result = ParametricPath.Create(path).ModifyDistance(Bottom, Top, 70);
            check = AssertSound(path, result);
            Assert.AreEqual(BarThickness + 70 - TotalHeight, check.GetDistance(Top, BarBottomLeft), 1e-9);
            Assert.AreEqual(3.0, Radius(result, CoveLeft), 1e-9);
            AssertUnchanged(path, result, Bottom, StemLeft, StemRight);
            // the whole bar moves, the second line of its lower side is aligned and moves too
            result = ParametricPath.Create(path).ModifyDistance(Bottom, Top, 70, moreSecond: new[] { BarBottomRight });
            check = AssertSound(path, result);
            Assert.AreEqual(70, check.GetDistance(Bottom, Top), 1e-9);
            Assert.AreEqual(BarThickness, check.GetDistance(Top, BarBottomLeft), 1e-9);
            Assert.AreEqual(BarThickness, check.GetDistance(Top, BarBottomRight), 1e-9);
        }

        [TestMethod]
        public void BarThickness_moves_both_aligned_lines()
        {
            Path path = TShape();
            Path result = ParametricPath.Create(path).ModifyDistance(Top, BarBottomRight, 20);
            ParametricPath check = AssertSound(path, result);
            Assert.AreEqual(20, check.GetDistance(Top, BarBottomRight), 1e-9);
            Assert.AreEqual(20, check.GetDistance(Top, BarBottomLeft), 1e-9);
            AssertUnchanged(path, result, Top, Bottom, RoundLeft, RoundRight);
        }

        [TestMethod]
        public void Rounding_and_cove_radius_change()
        {
            Path path = TShape();
            ParametricPath pp = ParametricPath.Create(path);
            Path result = pp.ModifyRadius(new[] { RoundLeft }, 6, false);
            AssertSound(path, result);
            Assert.AreEqual(6.0, Radius(result, RoundLeft), 1e-9);
            Assert.AreEqual(3.0, Radius(result, RoundRight), 1e-9);
            AssertUnchanged(path, result, BarBottomLeft, StemRight, Top, RoundRight);

            result = pp.ModifyRadius(new[] { CoveRight }, 5, false);
            AssertSound(path, result);
            Assert.AreEqual(5.0, Radius(result, CoveRight), 1e-9);
            Assert.IsTrue((Center(path, CoveRight) | Center(result, CoveRight)) < 1e-9, "the center of the cove stays in the corner");

            result = pp.ModifyRadius(new[] { RoundLeft, RoundRight, CoveLeft, CoveRight }, 4, false);
            AssertSound(path, result);
            foreach (int i in new[] { RoundLeft, RoundRight, CoveLeft, CoveRight }) Assert.AreEqual(4.0, Radius(result, i), 1e-9);
        }

        [TestMethod]
        public void Rounding_with_fixed_center_moves_the_lines()
        {
            Path path = TShape();
            Path result = ParametricPath.Create(path).ModifyRadius(new[] { RoundLeft }, 5, true);
            ParametricPath check = AssertSound(path, result);
            Assert.IsTrue((Center(path, RoundLeft) | Center(result, RoundLeft)) < 1e-9);
            Assert.AreEqual(StemWidth + 2, check.GetDistance(StemLeft, StemRight), 1e-9);
            Assert.AreEqual(TotalHeight + 2, check.GetDistance(Top, Bottom), 1e-9);
            Assert.AreEqual(3.0, Radius(result, RoundRight), 1e-9);
        }

        [TestMethod]
        public void Impossible_modifications_return_null()
        {
            Path path = TShape();
            ParametricPath pp = ParametricPath.Create(path);
            Assert.IsNull(pp.ModifyDistance(StemLeft, StemRight, 5), "no space for the two roundings");
            Assert.IsNull(pp.ModifyDistance(StemLeft, StemRight, 60), "the stem is wider than the bar");
            Assert.IsNull(pp.ModifyDistance(StemLeft, StemRight, 0));
            Assert.IsNull(pp.ModifyDistance(StemLeft, Bottom, 10), "not parallel");
            Assert.IsNull(pp.ModifyRadius(new[] { RoundLeft, RoundRight }, StemWidth, false));
            Assert.IsNull(pp.ModifyRadius(new[] { StemLeft }, 1, false), "not an arc");
        }

        [TestMethod]
        public void Original_and_attributes_are_preserved()
        {
            Path path = TShape(), reference = TShape();
            Path result = ParametricPath.Create(path).ModifyDistance(Top, Bottom, 70);
            AssertUnchanged(reference, path, Enumerable.Range(0, 12).ToArray());
            Assert.AreSame(path.ColorDef, result.ColorDef);
            Assert.AreSame(path.Layer, result.Layer);
            // and back again
            Path back = ParametricPath.Create(result).ModifyDistance(Top, Bottom, TotalHeight);
            AssertSound(path, back);
            AssertUnchanged(path, back, Enumerable.Range(0, 12).ToArray());
        }

        [TestMethod]
        public void Slot_length_changes()
        {
            Path path = Slot();
            ParametricPath pp = ParametricPath.Create(path);
            double centers = Center(path, SmallArc) | Center(path, BigArc);
            Assert.AreEqual(centers, pp.GetDistance(SmallArc, BigArc), 1e-9);
            double total = pp.GetDistance(SmallArc, BigArc, ParametricPath.ArcDistance.Overall);
            Assert.AreEqual(centers + SmallRadius + BigRadius, total, 1e-9);
            foreach (double length in new[] { 40.0, 150.0 })
            {
                Path result = pp.ModifyDistance(SmallArc, BigArc, length, arcDistance: ParametricPath.ArcDistance.Overall);
                ParametricPath check = AssertSound(path, result);
                Assert.AreEqual(length, check.GetDistance(SmallArc, BigArc, ParametricPath.ArcDistance.Overall), 1e-9);
                Assert.AreEqual(SmallRadius, Radius(result, SmallArc), 1e-9);
                Assert.AreEqual(BigRadius, Radius(result, BigArc), 1e-9);
                Assert.IsTrue((Center(path, SmallArc) | Center(result, SmallArc)) < 1e-9);
                GeoVector axis = Center(path, BigArc) - Center(path, SmallArc);
                Assert.IsTrue(Precision.SameNotOppositeDirection(axis, Center(result, BigArc) - Center(result, SmallArc)), "the axis is preserved");
            }
            Assert.IsNull(pp.ModifyDistance(SmallArc, BigArc, 5), "the small circle would be inside the big one");
        }

        [TestMethod]
        public void Slot_radius_changes_with_fixed_centers()
        {
            Path path = Slot();
            foreach (double radius in new[] { 3.0, BigRadius, 25.0 }) // smaller, equal (parallel lines) and larger than the other one
            {
                Path result = ParametricPath.Create(path).ModifyRadius(new[] { SmallArc }, radius, true);
                AssertSound(path, result);
                Assert.AreEqual(radius, Radius(result, SmallArc), 1e-9);
                Assert.AreEqual(BigRadius, Radius(result, BigArc), 1e-9);
                Assert.IsTrue((Center(path, SmallArc) | Center(result, SmallArc)) < 1e-9);
                Assert.IsTrue((Center(path, BigArc) | Center(result, BigArc)) < 1e-9);
            }
        }

        [TestMethod]
        public void Slot_radius_changes_with_fixed_lines()
        {
            Path path = Slot();
            Path result = ParametricPath.Create(path).ModifyRadius(new[] { SmallArc }, 9, false);
            AssertSound(path, result);
            Assert.AreEqual(9.0, Radius(result, SmallArc), 1e-9);
            Assert.IsTrue((Center(path, BigArc) | Center(result, BigArc)) < 1e-9);
            foreach (int i in new[] { Line1, Line2 })
            {
                Assert.IsTrue(Precision.SameNotOppositeDirection(path.Curve(i).StartDirection, result.Curve(i).StartDirection));
                Assert.AreEqual(0.0, Geometry.DistPL(result.Curve(i).StartPoint, path.Curve(i).StartPoint, path.Curve(i).StartDirection), 1e-9);
            }
        }

        [TestMethod]
        public void Width_of_parallel_slot_changes_the_radii()
        {
            Path path = MakePath(MakeLine(0, -5, 40, -5), MakeArc(40, 0, 5, -90, 180), MakeLine(40, 5, 0, 5), MakeArc(0, 0, 5, 90, 180));
            Path result = ParametricPath.Create(path).ModifyDistance(0, 2, 16, ParametricPath.DistanceMode.Symmetric);
            AssertSound(path, result);
            Assert.AreEqual(8.0, Radius(result, 1), 1e-9);
            Assert.AreEqual(8.0, Radius(result, 3), 1e-9);
            Assert.IsTrue((Center(path, 1) | Center(result, 1)) < 1e-9);
            Assert.IsTrue((Center(path, 3) | Center(result, 3)) < 1e-9);
        }

        [TestMethod]
        public void Open_path_in_an_arbitrary_plane()
        {
            Path path = MakePath(MakeLine(0, 0, 30, 0), MakeArc(30, 5, 5, -90, 90), MakeLine(35, 5, 35, 25), MakeLine(35, 25, 10, 25));
            ModOp m = ModOp.Translate(1000, -500, 200) * ModOp.Rotate(new GeoVector(1, 2, 3), SweepAngle.Deg(50));
            path.Modify(m);
            Path result = ParametricPath.Create(path).ModifyDistance(0, 3, 40);
            Assert.AreEqual(40, AssertSound(path, result).GetDistance(0, 3), 1e-9);
            AssertUnchanged(path, result, 0, 1);
            Assert.IsTrue((m * new GeoPoint(10, 40, 0) | result.EndPoint) < 1e-9, "the free end moves with its line");
        }

        [TestMethod]
        public void Tangential_arcs_stay_tangential()
        {
            // an S shaped connection of two parallel lines
            Path path = MakePath(MakeLine(-20, 0, 0, 0), MakeArc(0, 10, 10, -90, 60), MakeArc(20 * Math.Cos(Math.PI / 6), 0, 10, 150, -60),
                MakeLine(20 * Math.Cos(Math.PI / 6), 10, 50, 10));
            ParametricPath pp = ParametricPath.Create(path);
            Assert.AreEqual(ParametricPath.Joint.Tangential, pp.GetJoint(1));
            Path result = pp.ModifyDistance(0, 3, 14);
            Assert.AreEqual(14, AssertSound(path, result).GetDistance(0, 3), 1e-9);
            Assert.AreEqual(10.0, Radius(result, 1), 1e-9);
            Assert.AreEqual(10.0, Radius(result, 2), 1e-9);
            result = pp.ModifyRadius(new[] { 1 }, 7, false);
            AssertSound(path, result);
            Assert.AreEqual(7.0, Radius(result, 1), 1e-9);
            Assert.AreEqual(10.0, Radius(result, 2), 1e-9);
        }

        [TestMethod]
        public void Arcs_with_opposite_planes()
        {
            // the same rounded corner, but the plane of the arc is reversed
            Ellipse arc = Ellipse.Construct();
            arc.SetArcPlaneCenterRadiusAngles(new Plane(GeoPoint.Origin, GeoVector.XAxis, -GeoVector.YAxis), new GeoPoint(30, 5), 5, Math.PI / 2, -Math.PI / 2);
            Assert.IsTrue((arc.StartPoint | new GeoPoint(30, 0)) < 1e-9 && (arc.EndPoint | new GeoPoint(35, 5)) < 1e-9);
            Path path = MakePath(MakeLine(0, 0, 30, 0), arc, MakeLine(35, 5, 35, 25), MakeLine(35, 25, 0, 25), MakeLine(0, 25, 0, 0));
            Path result = ParametricPath.Create(path).ModifyRadius(new[] { 1 }, 8, false);
            AssertSound(path, result);
            Assert.IsTrue((Center(result, 1) | new GeoPoint(27, 8)) < 1e-9);
        }

        [TestMethod]
        public void New_self_intersection_is_rejected()
        {
            // a U shaped outline: the inner bottom line must not be moved below the outer bottom line
            Path path = MakePath(MakeLine(0, 0, 30, 0), MakeLine(30, 0, 30, 30), MakeLine(30, 30, 20, 30), MakeLine(20, 30, 20, 10),
                MakeLine(20, 10, 10, 10), MakeLine(10, 10, 10, 30), MakeLine(10, 30, 0, 30), MakeLine(0, 30, 0, 0));
            GeoVector down = -15 * GeoVector.YAxis;
            Assert.IsNull(ParametricPath.Create(path).MoveCurves(new Dictionary<int, GeoVector> { [4] = down }));
            Assert.IsNotNull(ParametricPath.Create(path).MoveCurves(new Dictionary<int, GeoVector> { [4] = 0.5 * down }));
        }

        [TestMethod]
        public void Unsupported_paths()
        {
            Assert.IsNull(ParametricPath.Create(MakePath(MakeLine(0, 0, 10, 0), MakeLine(10, 0, 20, 0))), "no defined plane");
            Ellipse ellipse = Ellipse.Construct();
            ellipse.SetEllipseCenterAxis(new GeoPoint(10, 5), 8 * GeoVector.XAxis, 5 * GeoVector.YAxis);
            Assert.IsNull(ParametricPath.Create(MakePath(ellipse)), "ellipses are not supported");
        }

        [TestMethod]
        public void Polylines_are_decomposed()
        {
            Polyline polyline = Polyline.Construct();
            polyline.SetPoints(new[] { new GeoPoint(10, 0), new GeoPoint(10, 20), new GeoPoint(0, 20), new GeoPoint(0, 0) }, false);
            Path path = MakePath(MakeLine(0, 0, 10, 0), polyline);
            ParametricPath pp = ParametricPath.Create(path);
            Assert.AreEqual(2, path.CurveCount, "the original is not modified");
            Assert.AreEqual(4, pp.Count);
            Path result = pp.ModifyDistance(0, 2, 30);
            Assert.AreEqual(30, AssertSound(pp.Path, result).GetDistance(0, 2), 1e-9);
        }

        [TestMethod]
        public void Closest_curve()
        {
            ParametricPath pp = ParametricPath.Create(TShape());
            int Find(double x, double y, out GeoPoint point) => pp.GetClosestCurve(new Axis(new GeoPoint(x, y, 100), new GeoVector(0, 0, -1)), out point);
            Assert.AreEqual(Bottom, Find(44, 41, out GeoPoint p));
            Assert.IsTrue((p | new GeoPoint(44, 40.12323943661973)) < 1e-9);
            Assert.AreEqual(RoundLeft, Find(36, 41, out _));
            Assert.AreEqual(BarBottomLeft, Find(28, 78, out _));
            Assert.AreEqual(CoveRight, Find(66, 88.5, out _));
            Assert.AreEqual(-1, pp.GetClosestCurve(new Axis(GeoPoint.Origin, GeoVector.XAxis), out _), "parallel to the plane");
        }

        [TestMethod]
        public void Proposals_for_the_T_shape()
        {
            ParametricPath pp = ParametricPath.Create(TShape());
            // the bottom line: width of the stem, height of the stem and total height
            List<ParametricPath.DistanceProposal> proposals = pp.GetDistanceProposals(Bottom);
            Assert.AreEqual(3, proposals.Count);
            Assert.AreEqual(StemWidth, proposals[0].Distance, 1e-9);
            Assert.AreEqual(ParametricPath.DistanceMode.Symmetric, proposals[0].Mode);
            Assert.AreEqual(TotalHeight - BarThickness, proposals[1].Distance, 1e-9);
            Assert.AreEqual(TotalHeight, proposals[2].Distance, 1e-9);
            Assert.IsTrue(proposals.Skip(1).All(p => p.Second == Bottom && p.Mode == ParametricPath.DistanceMode.MoveSecond));
            // the corners
            foreach (int i in new[] { RoundLeft, RoundRight, CoveLeft, CoveRight })
            {
                Assert.IsTrue(pp.IsCorner(i));
                Assert.AreEqual(0, pp.GetDistanceProposals(i).Count);
                Assert.IsTrue(pp.CanModifyRadius(new[] { i }, false, out bool centerMoves));
                Assert.AreEqual(i == RoundLeft || i == RoundRight, centerMoves);
            }
            CollectionAssert.AreEqual(new[] { CoveRight, CoveLeft, RoundLeft, RoundRight }, pp.GetArcsWithSameRadius(RoundLeft));
        }

        [TestMethod]
        public void Proposals_for_the_slot()
        {
            ParametricPath pp = ParametricPath.Create(Slot());
            double total = pp.GetDistance(SmallArc, BigArc, ParametricPath.ArcDistance.Overall);
            foreach (int i in new[] { SmallArc, BigArc, Line1, Line2 })
            {
                List<ParametricPath.DistanceProposal> proposals = pp.GetDistanceProposals(i);
                Assert.AreEqual(2, proposals.Count, $"curve {i}");
                Assert.AreEqual(total, proposals[0].Distance, 1e-9);
                Assert.AreEqual(total - SmallRadius - BigRadius, proposals[1].Distance, 1e-9);
            }
            Assert.IsFalse(pp.IsCorner(SmallArc));
            Assert.IsFalse(pp.IsCorner(BigArc));
            Assert.IsTrue(pp.CanModifyRadius(new[] { SmallArc }, true, out bool centerMoves));
            Assert.IsFalse(centerMoves);
            Assert.IsTrue(pp.CanModifyRadius(new[] { SmallArc }, false, out centerMoves));
            Assert.IsTrue(centerMoves);
        }

        [TestMethod]
        public void CopyGeometry_and_undo()
        {
            // this is how the result gets into the model
            Project project = Project.CreateSimpleProject();
            Path path = TShape(), reference = (Path)path.Clone();
            project.GetActiveModel().Add(path);
            Path result = ParametricPath.Create(path).ModifyDistance(Top, Bottom, 70);
            using (project.Undo.UndoFrame) path.CopyGeometry(result);
            Assert.AreEqual(70, AssertSound(reference, path).GetDistance(Top, Bottom), 1e-9);
            Assert.IsTrue(project.Undo.UndoLastStep());
            AssertUnchanged(reference, path, Enumerable.Range(0, 12).ToArray());
        }

        // The band with rounded corners. One side: 24, 25, 0 .. 8, the other side: 10 .. 22, the ends: 9 and 23. Some lines and arcs are divided
        private static Path BandPath() => ReadPath(26, "ParametricPathBand");
        private const double BandWidth = 10.2367;
        private static readonly int[] bandSide1 = { 24, 25, 0, 1, 2, 3, 4, 5, 6, 7, 8 }, bandSide2 = { 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22 };

        [TestMethod]
        public void Band_is_recognized_from_every_curve()
        {
            ParametricPath pp = ParametricPath.Create(BandPath());
            foreach (int i in bandSide1.Concat(bandSide2))
            {
                ParametricPath.Band band = pp.GetBand(i, GeoPoint.Invalid);
                Assert.IsNotNull(band, $"curve {i}");
                Assert.AreEqual(BandWidth, band.Width, 1e-3);
                Assert.AreEqual(BandWidth, band.FirstPoint | band.SecondPoint, 1e-3);
                CollectionAssert.AreEquivalent(bandSide1.Contains(i) ? bandSide1 : bandSide2, band.Second, $"curve {i}");
                CollectionAssert.AreEquivalent(bandSide1.Contains(i) ? bandSide2 : bandSide1, band.First, $"curve {i}");
            }
            Assert.IsNull(pp.GetBand(9, GeoPoint.Invalid));
            Assert.IsNull(pp.GetBand(23, GeoPoint.Invalid));
            // the T and the slotted hole are no bands
            foreach (Path path in new[] { TShape(), Slot() })
            {
                ParametricPath other = ParametricPath.Create(path);
                for (int i = 0; i < other.Count; i++) Assert.IsNull(other.GetBand(i, GeoPoint.Invalid));
            }
        }

        [TestMethod]
        [DataRow(6.0, ParametricPath.DistanceMode.Symmetric)]
        [DataRow(14.0, ParametricPath.DistanceMode.Symmetric)]
        [DataRow(12.0, ParametricPath.DistanceMode.MoveSecond)]
        [DataRow(5.0, ParametricPath.DistanceMode.MoveFirst)]
        public void Band_width(double width, ParametricPath.DistanceMode mode)
        {
            Path path = BandPath();
            ParametricPath pp = ParametricPath.Create(path);
            ParametricPath.Band band = pp.GetBand(3, GeoPoint.Invalid);
            Path result = pp.ModifyBandWidth(band, width, mode);
            ParametricPath modified = AssertSound(path, result);
            foreach (int i in bandSide1.Concat(bandSide2)) Assert.AreEqual(width, modified.GetBand(i, GeoPoint.Invalid).Width, 1e-6, $"curve {i}");
            foreach (int i in new[] { 0, 2, 4, 6, 15, 17, 19 }) Assert.AreEqual(0.0, Center(path, i) | Center(result, i), 1e-6); // still concentric
            if (mode == ParametricPath.DistanceMode.MoveSecond) AssertUnchanged(path, result, 11, 12, 13, 14, 15, 16, 17, 18, 19);
            if (mode == ParametricPath.DistanceMode.MoveFirst) AssertUnchanged(path, result, 0, 1, 2, 3, 4, 5, 6, 7);
        }

        [TestMethod]
        public void Band_width_impossible()
        {
            ParametricPath pp = ParametricPath.Create(BandPath());
            ParametricPath.Band band = pp.GetBand(3, GeoPoint.Invalid);
            Assert.IsNull(pp.ModifyBandWidth(band, 0.0));
            Assert.IsNull(pp.ModifyBandWidth(band, 20.0)); // the inner radius of 3.16 would become negative
        }

        [TestMethod]
        public void Band_with_round_ends()
        {
            // a bent band of width 4 with a half circle at one end
            Path path = MakePath(MakeLine(0, 0, 20, 0), MakeArc(20, 8, 8, 270, 90), MakeLine(28, 8, 28, 30), MakeArc(26, 30, 2, 0, 180),
                MakeLine(24, 30, 24, 8), MakeArc(20, 8, 4, 0, -90), MakeLine(20, 4, 0, 4), MakeLine(0, 4, 0, 0));
            ParametricPath pp = ParametricPath.Create(path);
            foreach (ParametricPath.DistanceMode mode in Enum.GetValues(typeof(ParametricPath.DistanceMode)))
            {
                Path result = pp.ModifyBandWidth(pp.GetBand(0, GeoPoint.Invalid), 6, mode);
                ParametricPath modified = AssertSound(path, result);
                Assert.AreEqual(3, Radius(result, 3), 1e-9);
                Assert.AreEqual(6, modified.GetDistance(0, 6), 1e-9);
                Assert.AreEqual(6, modified.GetDistance(2, 4), 1e-9);
            }
        }

        [TestMethod]
        public void Telescope_lines()
        {
            Path path = BandPath();
            ParametricPath pp = ParametricPath.Create(path);
            foreach (int i in new[] { 1, 3, 5, 14, 16, 18, 20, 25 })
            {
                ParametricPath.Telescope telescope = pp.GetTelescope(i, GeoPoint.Invalid);
                Assert.IsNotNull(telescope, $"line {i}");
                Assert.IsFalse(telescope.IsBend);
                Path[] results = Enum.GetValues(typeof(ParametricPath.DistanceMode)).Cast<ParametricPath.DistanceMode>()
                    .Select(mode => pp.ModifyTelescope(telescope, telescope.Value + 10, mode)).ToArray();
                foreach (Path result in results)
                {
                    ParametricPath modified = AssertSound(path, result);
                    Assert.AreEqual(path.Curve(i).Length + 10, result.Curve(i).Length, 1e-9);
                    Assert.AreEqual(path.Curve(telescope.Opposite).Length + 10, result.Curve(telescope.Opposite).Length, 1e-9);
                    foreach (int k in telescope.First.Concat(telescope.Second)) Assert.AreEqual(path.Curve(k).Length, result.Curve(k).Length, 1e-9);
                    Assert.AreEqual(BandWidth, modified.GetBand(i, GeoPoint.Invalid).Width, 1e-3);
                }
                AssertUnchanged(path, results[(int)ParametricPath.DistanceMode.MoveSecond], telescope.First);
                AssertUnchanged(path, results[(int)ParametricPath.DistanceMode.MoveFirst], telescope.Second);
                Assert.IsNull(pp.ModifyTelescope(telescope, telescope.Value - path.Curve(i).Length));
            }
        }

        [TestMethod]
        public void Telescope_bends()
        {
            Path path = BandPath();
            ParametricPath pp = ParametricPath.Create(path);
            foreach (int i in new[] { 0, 2, 4, 6, 13, 15, 17, 19 })
            {
                ParametricPath.Telescope telescope = pp.GetTelescope(i, GeoPoint.Invalid);
                Assert.IsNotNull(telescope, $"arc {i}");
                Assert.IsTrue(telescope.IsBend);
                foreach (double difference in new[] { -0.2, 0.1 })
                {
                    Path result = pp.ModifyTelescope(telescope, telescope.Value + difference);
                    ParametricPath modified = AssertSound(path, result);
                    Assert.AreEqual(telescope.Value + difference, modified.GetTelescope(i, GeoPoint.Invalid).Value, 1e-9);
                    Assert.AreEqual(Radius(path, i), Radius(result, i), 1e-9);
                    foreach (int k in telescope.First.Concat(telescope.Second)) Assert.AreEqual(path.Curve(k).Length, result.Curve(k).Length, 1e-9);
                    Assert.AreEqual(BandWidth, modified.GetBand(i, GeoPoint.Invalid).Width, 1e-3);
                    AssertUnchanged(path, result, telescope.First);
                }
            }
            // the bend at 6 and 7 is divided, the whole angle is reported
            Assert.AreEqual(99.284, pp.GetTelescope(6, GeoPoint.Invalid).Value * 180 / Math.PI, 1e-2);
            Assert.AreEqual(99.284, pp.GetTelescope(12, GeoPoint.Invalid).Value * 180 / Math.PI, 1e-2);
        }

        [TestMethod]
        public void Telescope_other_paths()
        {
            // the stem of the T
            Path t = TShape();
            ParametricPath pp = ParametricPath.Create(t);
            ParametricPath.Telescope stem = pp.GetTelescope(StemLeft, GeoPoint.Invalid);
            Path result = pp.ModifyTelescope(stem, stem.Value + 5);
            Assert.AreEqual(TotalHeight + 5, AssertSound(t, result).GetDistance(Top, Bottom), 1e-9);
            // the lines of the slotted hole are not parallel, the arcs not concentric
            ParametricPath slot = ParametricPath.Create(Slot());
            for (int i = 0; i < slot.Count; i++) Assert.IsNull(slot.GetTelescope(i, GeoPoint.Invalid));
            // an open path, e.g. the center line of a pipe
            Path open = MakePath(MakeLine(0, 0, 20, 0), MakeArc(20, 5, 5, 270, 90), MakeLine(25, 5, 25, 10));
            ParametricPath pipe = ParametricPath.Create(open);
            result = pipe.ModifyTelescope(pipe.GetTelescope(1, GeoPoint.Invalid), Math.PI / 4);
            AssertSound(open, result);
            Assert.AreEqual(0.0, result.EndDirection.Normalized * new GeoVector(1, -1, 0), 1e-9);
            result = pipe.ModifyTelescope(pipe.GetTelescope(0, GeoPoint.Invalid), 25);
            AssertUnchanged(open, result, 1, 2); // the shorter part before the line, which is only its start point, moves
            Assert.AreEqual(25, result.Curve(0).Length, 1e-9);
        }

        [TestMethod]
        [DataRow(false)]
        [DataRow(true)]
        public void Band_radius_is_coupled(bool keepCenter)
        {
            Path path = BandPath();
            ParametricPath pp = ParametricPath.Create(path);
            // the arcs of the four bends, some of them are divided
            foreach ((int[] side1, int[] side2) in new[] { (new[] { 0 }, new[] { 19 }), (new[] { 2 }, new[] { 17 }), (new[] { 4 }, new[] { 15 }), (new[] { 6, 7 }, new[] { 11, 12, 13 }) })
            {
                int[] bend = side1.Concat(side2).ToArray();
                foreach (int arc in bend)
                {
                    CollectionAssert.AreEquivalent(bend.Where(i => i != arc).ToArray(), pp.GetCoupledArcs(new[] { arc }), $"arc {arc}");
                    foreach (double difference in new[] { -1.0, 2.0 })
                    {
                        Path result = pp.ModifyRadius(new[] { arc }, Radius(path, arc) + difference, keepCenter);
                        ParametricPath modified = AssertSound(path, result);
                        foreach (int i in bend)
                        {
                            Assert.AreEqual(Radius(path, i) + difference, Radius(result, i), 1e-6);
                            Assert.AreEqual(0.0, Center(result, i) | Center(result, arc), 1e-6);
                            if (keepCenter) Assert.AreEqual(0.0, Center(result, i) | Center(path, i), 1e-6);
                        }
                        // the band has the same width everywhere
                        ParametricPath.Band band = modified.GetBand(arc, GeoPoint.Invalid);
                        Assert.AreEqual(BandWidth, band.Width, 1e-3);
                        Assert.AreEqual(bandSide1.Length + bandSide2.Length, band.First.Length + band.Second.Length, $"arc {arc}");
                    }
                }
            }
            Assert.IsNull(pp.ModifyRadius(new[] { 0 }, 10.0, keepCenter)); // the opposite radius would become negative
        }

        [TestMethod]
        public void Ring_sector_radii_are_independent()
        {
            Path path = MakePath(MakeArc(0, 0, 10, 0, 90), MakeLine(0, 10, 0, 6), MakeArc(0, 0, 6, 90, -90), MakeLine(6, 0, 10, 0));
            ParametricPath pp = ParametricPath.Create(path);
            Assert.AreEqual(0, pp.GetCoupledArcs(new[] { 0 }).Length);
            Path result = pp.ModifyRadius(new[] { 0 }, 12, true);
            AssertSound(path, result);
            Assert.AreEqual(12, Radius(result, 0), 1e-9);
            Assert.AreEqual(6, Radius(result, 2), 1e-9);
        }

        private static Path Rectangle(double width, double height) => MakePath(MakeLine(0, 0, width, 0), MakeLine(width, 0, width, height),
            MakeLine(width, height, 0, height), MakeLine(0, height, 0, 0));

        private static double Area(Path path)
        {
            CADability.Shapes.Border border = new CADability.Shapes.Border(path.GetProjectedCurve(Plane.XYPlane));
            return Math.Abs(border.Area);
        }

        private static void AssertConnected(Path? path, int curveCount, bool tangentialArcs)
        {
            Assert.IsNotNull(path, "the modification failed");
            Assert.AreEqual(curveCount, path.CurveCount);
            for (int i = 0; i < path.CurveCount; i++)
            {
                if (i == path.CurveCount - 1 && !path.IsClosed) break;
                ICurve next = path.Curve((i + 1) % path.CurveCount);
                Assert.IsTrue((path.Curve(i).EndPoint | next.StartPoint) < 1e-9, $"gap after curve {i}");
                if (tangentialArcs && (path.Curve(i) is Ellipse || next is Ellipse))
                {
                    Assert.AreEqual(1.0, path.Curve(i).EndDirection.Normalized * next.StartDirection.Normalized, 1e-9, $"not tangential after curve {i}");
                }
            }
        }

        [TestMethod]
        public void Corners_of_the_examples()
        {
            ParametricPath t = ParametricPath.Create(TShape());
            CollectionAssert.AreEquivalent(new[] { BarRight, CoveRight, Top, CoveLeft, BarLeft, BarBottomLeft, StemRight, BarBottomRight }, t.GetCorners());
            Assert.AreEqual(0, ParametricPath.Create(Slot()).GetCorners().Length);
            CollectionAssert.AreEquivalent(new[] { 8, 9, 22, 23 }, ParametricPath.Create(BandPath()).GetCorners());
            Path rectangle = Rectangle(20, 10);
            ParametricPath pp = ParametricPath.Create(rectangle);
            Assert.AreEqual(0, pp.GetClosestCorner(0, new GeoPoint(15, 0)));
            Assert.AreEqual(3, pp.GetClosestCorner(0, new GeoPoint(5, 0)));
        }

        [TestMethod]
        public void Round_and_unround_rectangle()
        {
            foreach (Path rectangle in new[] { Rectangle(20, 10), (Path)Rectangle(20, 10).Clone() })
            {
                ParametricPath pp = ParametricPath.Create(rectangle);
                Path single = pp.RoundCorners(new[] { 3 }, 2);
                AssertConnected(single, 5, true);
                Assert.AreEqual(200 - (4 - Math.PI), Area(single), 1e-9);
                Path all = pp.RoundCorners(pp.GetCorners(), 2);
                AssertConnected(all, 8, true);
                Assert.AreEqual(200 - 4 * (4 - Math.PI), Area(all), 1e-9);
                // both short sides vanish
                Path slot = pp.RoundCorners(pp.GetCorners(), 5);
                AssertConnected(slot, 6, true);
                Assert.AreEqual(100 + 25 * Math.PI, Area(slot), 1e-9);
                Assert.IsNull(pp.RoundCorners(pp.GetCorners(), 5.1));
                // remove one or all roundings
                ParametricPath rounded = ParametricPath.Create(all);
                int arc = Enumerable.Range(0, 8).First(i => all.Curve(i) is Ellipse);
                int[] toRemove = rounded.GetRemovableCurves(arc);
                CollectionAssert.AreEqual(new[] { arc }, toRemove);
                AssertConnected(rounded.RemoveCurves(toRemove), 7, true);
                int[] same = rounded.GetSameRemovableCurves(arc, out int number);
                Assert.AreEqual(4, number);
                Path sharp = rounded.RemoveCurves(same);
                AssertConnected(sharp, 4, true);
                Assert.AreEqual(200, Area(sharp), 1e-9);
                Assert.AreEqual(0, rounded.GetRemovableCurves((arc + 1) % 8).Length); // a side of the rectangle
            }
        }

        [TestMethod]
        public void Chamfer_and_unchamfer()
        {
            ParametricPath pp = ParametricPath.Create(Rectangle(20, 10));
            Path all = pp.ChamferCorners(pp.GetCorners(), 2, 2);
            AssertConnected(all, 8, false);
            Assert.AreEqual(200 - 4 * 2, Area(all), 1e-9);
            Path single = pp.ChamferCorners(new[] { 0 }, 3, 1);
            AssertConnected(single, 5, false);
            Assert.IsTrue((single.Curve(1).StartPoint | new GeoPoint(17, 0)) < 1e-9);
            Assert.IsTrue((single.Curve(1).EndPoint | new GeoPoint(20, 1)) < 1e-9);
            Assert.IsNull(pp.ChamferCorners(pp.GetCorners(), 6, 6));
            // the chamfer is longer than the rest of the short side
            ParametricPath longChamfer = ParametricPath.Create(ParametricPath.Create(Rectangle(20, 5)).ChamferCorners(new[] { 0 }, 3, 3));
            CollectionAssert.AreEqual(new[] { 1 }, longChamfer.GetRemovableCurves(1));
            foreach (int side in new[] { 0, 2, 3, 4 }) Assert.AreEqual(0, longChamfer.GetRemovableCurves(side).Length);
            ParametricPath chamfered = ParametricPath.Create(all);
            foreach (int side in new[] { 0, 2, 4, 6 }) Assert.AreEqual(0, chamfered.GetRemovableCurves(side).Length);
            CollectionAssert.AreEqual(new[] { 1 }, chamfered.GetRemovableCurves(1));
            int[] same = chamfered.GetSameRemovableCurves(1, out int number);
            Assert.AreEqual(4, number);
            Path sharp = chamfered.RemoveCurves(same);
            AssertConnected(sharp, 4, false);
            Assert.AreEqual(200, Area(sharp), 1e-9);
        }

        [TestMethod]
        public void Round_corners_with_arcs()
        {
            // the T: concave corners and corners between the coves and the lines
            Path t = TShape();
            ParametricPath pp = ParametricPath.Create(t);
            foreach (int corner in pp.GetCorners())
            {
                Path result = pp.RoundCorners(new[] { corner }, 0.7);
                AssertConnected(result, 13, false);
                Ellipse arc = (Ellipse)result.Curve(corner + 1);
                Assert.AreEqual(0.7, arc.MajorRadius, 1e-9);
                Assert.IsTrue(Math.Abs(arc.SweepParameter) < Math.PI);
                Assert.AreEqual(1.0, result.Curve(corner).EndDirection.Normalized * arc.StartDirection.Normalized, 1e-9);
                Assert.AreEqual(1.0, arc.EndDirection.Normalized * result.Curve((corner + 2) % 13).StartDirection.Normalized, 1e-9);
                Path back = ParametricPath.Create(result).RemoveCurves(new[] { corner + 1 });
                AssertUnchanged(t, back, Enumerable.Range(0, 12).ToArray());
            }
            // two arcs
            Path lens = MakePath(MakeArc(0, -3, 5, 30, 120), MakeArc(0, 2, 5, 210, 120));
            ParametricPath lensPath = ParametricPath.Create(lens);
            CollectionAssert.AreEqual(new[] { 0, 1 }, lensPath.GetCorners());
            AssertConnected(lensPath.RoundCorners(new[] { 0, 1 }, 0.5), 4, true);
        }

        [TestMethod]
        public void Remove_roundings_of_the_examples()
        {
            Path t = TShape();
            ParametricPath pp = ParametricPath.Create(t);
            foreach (int arc in new[] { CoveLeft, CoveRight, RoundLeft, RoundRight }) CollectionAssert.AreEqual(new[] { arc }, pp.GetRemovableCurves(arc));
            foreach (int line in new[] { BarLeft, Top, Bottom, StemLeft }) Assert.AreEqual(0, pp.GetRemovableCurves(line).Length);
            int[] same = pp.GetSameRemovableCurves(CoveLeft, out int number);
            Assert.AreEqual(4, number);
            Path sharp = pp.RemoveCurves(same);
            AssertConnected(sharp, 8, false);
            Assert.AreEqual(BarWidth * BarThickness + StemWidth * (TotalHeight - BarThickness), Area(sharp), 1e-6);
            // the ends of a slotted hole are no roundings
            ParametricPath slot = ParametricPath.Create(Slot());
            Assert.AreEqual(0, slot.GetRemovableCurves(SmallArc).Length);
            Assert.AreEqual(0, slot.GetRemovableCurves(BigArc).Length);
            // both sides of a band
            ParametricPath band = ParametricPath.Create(BandPath());
            CollectionAssert.AreEquivalent(new[] { 6, 7, 11, 12, 13 }, band.GetRemovableCurves(12));
            // three bends with the outer radius 19.1, the inner arcs are also removed
            CollectionAssert.AreEquivalent(new[] { 2, 4, 6, 7, 11, 12, 13, 15, 17 }, band.GetSameRemovableCurves(15, out number));
            Assert.AreEqual(3, number);
            AssertConnected(band.RemoveCurves(band.GetSameRemovableCurves(15, out _)), 26 - 9, false);
            foreach (int arc in new[] { 0, 2, 4, 6 })
            {
                int[] bend = band.GetRemovableCurves(arc);
                AssertConnected(band.RemoveCurves(bend), 26 - bend.Length, false);
            }
        }

        [TestMethod]
        public void Corners_of_open_path()
        {
            Path open = MakePath(MakeLine(0, 0, 10, 0), MakeLine(10, 0, 10, 10));
            ParametricPath pp = ParametricPath.Create(open);
            CollectionAssert.AreEqual(new[] { 0 }, pp.GetCorners());
            Path rounded = pp.RoundCorners(new[] { 0 }, 3);
            AssertConnected(rounded, 3, true);
            Assert.IsFalse(rounded.IsClosed);
            Assert.IsNull(pp.RoundCorners(new[] { 0 }, 11));
            ParametricPath roundedPath = ParametricPath.Create(rounded);
            Assert.AreEqual(0, roundedPath.GetRemovableCurves(0).Length);
            AssertUnchanged(open, roundedPath.RemoveCurves(roundedPath.GetRemovableCurves(1)), 0, 1);
            // undo with a different number of curves
            Project project = Project.CreateSimpleProject();
            project.GetActiveModel().Add(open);
            Path reference = (Path)open.Clone();
            using (project.Undo.UndoFrame) open.CopyGeometry(rounded);
            Assert.AreEqual(3, open.CurveCount);
            Assert.IsTrue(project.Undo.UndoLastStep());
            Assert.AreEqual(2, open.CurveCount);
            AssertUnchanged(reference, open, 0, 1);
        }

        private static GeoPoint Vertex(Path path, int index) => index < path.CurveCount ? path.Curve(index).StartPoint : path.Curve(index - 1).EndPoint;

        /// <summary>Moves the vertex and checks that it is there and that the kind of all connections is unchanged</summary>
        private static Path MoveVertex(Path path, int index, double dx, double dy)
        {
            ParametricPath pp = ParametricPath.Create(path);
            GeoPoint target = Vertex(path, index) + new GeoVector(dx, dy, 0);
            Path? result = pp.MoveVertex(index, target);
            Assert.IsNotNull(result, $"vertex {index} could not be moved by {dx}, {dy}");
            Assert.IsTrue((Vertex(result, index) | target) < 1e-7, $"vertex {index} is not at the specified position");
            ParametricPath modified = ParametricPath.Create(result);
            Assert.AreEqual(pp.Count, modified.Count);
            for (int i = 0; i < path.CurveCount; i++)
            {
                if (i == path.CurveCount - 1 && !path.IsClosed) break;
                Assert.IsTrue((result.Curve(i).EndPoint | result.Curve((i + 1) % pp.Count).StartPoint) < 1e-9, $"gap after curve {i}");
                if (pp.GetJoint(i) != ParametricPath.Joint.Connected) Assert.AreEqual(pp.GetJoint(i), modified.GetJoint(i), $"connection after curve {i}, vertex {index} moved by {dx}, {dy}");
            }
            return result;
        }

        private static void AssertVertices(Path path, params double[] xy)
        {
            for (int i = 0; i < xy.Length / 2; i++) Assert.IsTrue((Vertex(path, i) | new GeoPoint(xy[2 * i], xy[2 * i + 1])) < 1e-7, $"vertex {i} is at {Vertex(path, i)}");
        }

        [TestMethod]
        public void Move_vertex_of_rectangle_and_polygon()
        {
            AssertVertices(MoveVertex(Rectangle(20, 10), 2, 3, -2), 0, 0, 23, 0, 23, 8, 0, 8);
            AssertVertices(MoveVertex(Rectangle(20, 10), 0, 3, -2), 3, -2, 20, -2, 20, 10, 3, 10);
            AssertVertices(MoveVertex(Rectangle(20, 10), 4, 3, -2), 3, -2, 20, -2, 20, 10, 3, 10);
            // no conditions: like a polyline
            Path triangle = MakePath(MakeLine(0, 0, 10, 1), MakeLine(10, 1, 4, 8), MakeLine(4, 8, 0, 0));
            AssertVertices(MoveVertex(triangle, 1, 2, 3), 0, 0, 12, 4, 4, 8);
            // a right angle and two other angles
            Path rightTriangle = MakePath(MakeLine(0, 0, 10, 0), MakeLine(10, 0, 0, 8), MakeLine(0, 8, 0, 0));
            AssertVertices(MoveVertex(rightTriangle, 1, 2, 1), 0, 1, 12, 1, 0, 8);
            AssertVertices(MoveVertex(rightTriangle, 0, 2, 1), 2, 1, 10 - 1.25, 1, 2, 6.4);
        }

        [TestMethod]
        public void Move_vertex_of_rounded_rectangle()
        {
            ParametricPath pp = ParametricPath.Create(Rectangle(20, 10));
            Path rounded = pp.RoundCorners(pp.GetCorners(), 2);
            for (int i = 0; i < 8; i++)
            {
                foreach ((double dx, double dy) in new[] { (1.0, 0.0), (0.0, 1.0), (-1.5, 0.7), (2.0, -1.0) })
                {
                    Path result = MoveVertex(rounded, i, dx, dy);
                    for (int j = 0; j < 8; j++) if (result.Curve(j) is Ellipse) Assert.AreEqual(2.0, Radius(result, j), 1e-7);
                    BoundingBox before = rounded.GetBoundingCube(), after = result.GetBoundingCube();
                    // only the two adjacent sides move
                    Assert.AreEqual(Math.Abs(dx), Math.Abs(after.Xmin - before.Xmin) + Math.Abs(after.Xmax - before.Xmax), 1e-6);
                    Assert.AreEqual(Math.Abs(dy), Math.Abs(after.Ymin - before.Ymin) + Math.Abs(after.Ymax - before.Ymax), 1e-6);
                }
            }
            // out of range
            Assert.IsNull(ParametricPath.Create(rounded).MoveVertex(1, Vertex(rounded, 1) + new GeoVector(-100, 0, 0)));
        }

        [TestMethod]
        public void Move_vertices_of_the_examples()
        {
            foreach (Path path in new[] { TShape(), Slot(), BandPath() })
            {
                double size = path.GetBoundingCube().Size;
                for (int i = 0; i < path.CurveCount; i++)
                {
                    foreach ((double dx, double dy) in new[] { (0.002, 0.0), (0.0, -0.002), (-0.001, 0.0015) }) MoveVertex(path, i, dx * size, dy * size);
                    AssertUnchanged(path, ParametricPath.Create(path).MoveVertex(i, Vertex(path, i)), Enumerable.Range(0, path.CurveCount).ToArray());
                }
            }
        }

        [TestMethod]
        public void Move_vertex_of_slot_keeps_opposite_end()
        {
            Path slot = Slot();
            double size = slot.GetBoundingCube().Size;
            for (int i = 0; i < 4; i++)
            {
                int moved = i == SmallArc || i == (SmallArc + 1) % 4 ? SmallArc : BigArc, other = moved == SmallArc ? BigArc : SmallArc;
                foreach ((double dx, double dy) in new[] { (0.05, 0.0), (0.0, 0.05), (-0.05, 0.08) })
                {
                    Path result = MoveVertex(slot, i, dx * size, dy * size);
                    Assert.IsTrue((Center(result, other) | Center(slot, other)) < 1e-7, $"vertex {i}: the opposite end moved");
                    Assert.AreEqual(Radius(slot, other), Radius(result, other), 1e-7);
                    Assert.AreEqual(Radius(slot, moved), Radius(result, moved), 1e-7);
                }
            }
        }

        [TestMethod]
        public void Move_vertex_out_of_range_is_fast()
        {   // the vertices are dragged with the mouse, so impossible positions must also be detected without noticeable delay
            Path path = BandPath();
            double size = path.GetBoundingCube().Size;
            System.Diagnostics.Stopwatch longest = new System.Diagnostics.Stopwatch();
            for (int i = 0; i < path.CurveCount; i++)
            {
                foreach ((double dx, double dy) in new[] { (0.5, 0.0), (-0.3, 0.6) })
                {
                    ParametricPath pp = ParametricPath.Create(path);
                    System.Diagnostics.Stopwatch stopwatch = System.Diagnostics.Stopwatch.StartNew();
                    pp.MoveVertex(i, Vertex(path, i) + new GeoVector(dx * size, dy * size, 0));
                    stopwatch.Stop();
                    if (stopwatch.Elapsed > longest.Elapsed) longest = stopwatch;
                }
            }
            Console.WriteLine($"longest: {longest.ElapsedMilliseconds} ms");
            Assert.IsTrue(longest.ElapsedMilliseconds < 2000);
        }

        [TestMethod]
        public void Move_vertex_of_open_path()
        {
            Path angle = MakePath(MakeLine(0, 0, 10, 0), MakeLine(10, 0, 10, 10));
            AssertVertices(MoveVertex(angle, 1, 2, 1), 0, 1, 12, 1, 12, 10);
            AssertVertices(MoveVertex(angle, 0, -2, 1), -2, 1, 10, 1, 10, 10);
            AssertVertices(MoveVertex(angle, 2, 1, 1), 0, 0, 11, 0, 11, 11);
            Path rounded = ParametricPath.Create(angle).RoundCorners(new[] { 0 }, 3);
            AssertVertices(MoveVertex(rounded, 1, 2, 0), 0, 0, 9, 0, 12, 3, 12, 10);
            AssertVertices(MoveVertex(rounded, 0, -2, 1), -2, 1, 7, 1, 10, 4, 10, 10);
            // an arc and its chord without condition
            Path segment = MakePath(MakeArc(0, 0, 5, 30, 120), MakeLine(-5 * Math.Cos(Math.PI / 6), 2.5, 5 * Math.Cos(Math.PI / 6), 2.5));
            Path moved = MoveVertex(segment, 0, 0.5, 0.5);
            Assert.IsTrue((Vertex(moved, 1) | Vertex(segment, 1)) < 1e-7);
            Assert.AreEqual(5, Radius(moved, 0), 1e-7);
            // the chord is longer than the diameter: the radius must change
            Assert.IsTrue(Radius(MoveVertex(segment, 0, 4, 0), 0) > 6);
        }

        private static void AssertSameInfiniteLine(Path original, Path result, int line)
        {
            Line a = (Line)original.Curve(line), b = (Line)result.Curve(line);
            Assert.IsTrue(Geometry.DistPL(b.StartPoint, a.StartPoint, a.EndPoint) < 1e-7 && Geometry.DistPL(b.EndPoint, a.StartPoint, a.EndPoint) < 1e-7, $"line {line} moved");
        }

        [TestMethod]
        public void Modify_angle_at_corner()
        {
            Path rectangle = Rectangle(20, 10);
            ParametricPath pp = ParametricPath.Create(rectangle);
            double tan = Math.Tan(Math.PI / 18);
            ParametricPath.LineAngle lower = pp.GetLineAngle(1, new GeoPoint(20, 2)), upper = pp.GetLineAngle(1, new GeoPoint(20, 8));
            Assert.AreEqual(0, lower.Reference);
            Assert.AreEqual(2, upper.Reference);
            Assert.AreEqual(Math.PI / 2, lower.Value, 1e-9);
            AssertVertices(pp.ModifyLineAngle(lower, 80 * Math.PI / 180), 0, 0, 20, 0, 20 - 10 * tan, 10, 0, 10);
            AssertVertices(pp.ModifyLineAngle(upper, 80 * Math.PI / 180), 0, 0, 20 - 10 * tan, 0, 20, 10, 0, 10);
            AssertVertices(pp.ModifyLineAngle(upper, 100 * Math.PI / 180), 0, 0, 20 + 10 * tan, 0, 20, 10, 0, 10);
            Assert.IsNull(pp.ModifyLineAngle(lower, 10 * Math.PI / 180)); // the upper line would vanish
            // the free end of an open path is rotated
            Path angle = MakePath(MakeLine(0, 0, 10, 0), MakeLine(10, 0, 10, 5), MakeLine(10, 5, 10, 10));
            ParametricPath open = ParametricPath.Create(angle);
            Path rotated = open.ModifyLineAngle(open.GetLineAngle(2, new GeoPoint(10, 9)), Math.PI / 3);
            AssertVertices(rotated, 0, 0, 10, 0, 10 - 5 * 0.5, 5 * Math.Sqrt(0.75), 5, 10 * Math.Sqrt(0.75));
        }

        [TestMethod]
        public void Modify_angle_of_stem()
        {
            Path t = TShape();
            ParametricPath pp = ParametricPath.Create(t);
            Line stem = (Line)t.Curve(StemRight);
            GeoPoint top = stem.StartPoint.y > stem.EndPoint.y ? stem.StartPoint : stem.EndPoint, bottom = stem.StartPoint.y > stem.EndPoint.y ? stem.EndPoint : stem.StartPoint;
            ParametricPath.LineAngle atTop = pp.GetLineAngle(StemRight, top), atBottom = pp.GetLineAngle(StemRight, bottom);
            Assert.AreEqual(BarBottomRight, atTop.Reference);
            Assert.IsTrue((atTop.Pivot | top) < 1e-9);
            Assert.AreEqual(Bottom, atBottom.Reference);
            CollectionAssert.AreEqual(new[] { RoundRight }, atBottom.Arc);
            Assert.IsTrue((atBottom.Pivot | Center(t, RoundRight)) < 1e-9);
            foreach (ParametricPath.LineAngle angle in new[] { atTop, atBottom })
            {
                Assert.AreEqual(Math.PI / 2, angle.Value, 1e-9);
                foreach (double degrees in new[] { 88.0, 92.0 })
                {
                    Path result = pp.ModifyLineAngle(angle, degrees * Math.PI / 180);
                    Assert.IsNotNull(result);
                    ParametricPath modified = ParametricPath.Create(result);
                    Assert.AreEqual(degrees * Math.PI / 180, modified.GetLineAngle(StemRight, angle.AtEnd).Value, 1e-9);
                    // the other lines stay in place, the rounding is still tangential and has the same radius
                    for (int i = 0; i < t.CurveCount; i++) if (t.Curve(i) is Line && i != StemRight) AssertSameInfiniteLine(t, result, i);
                    for (int i = 0; i < t.CurveCount; i++) if (t.Curve(i) is Ellipse) Assert.AreEqual(Radius(t, i), Radius(result, i), 1e-7);
                    Assert.AreEqual(ParametricPath.Joint.Tangential, modified.GetJoint(RoundRight));
                    Assert.AreEqual(ParametricPath.Joint.Tangential, modified.GetJoint((RoundRight + t.CurveCount - 1) % t.CurveCount));
                    GeoPoint pivot = angle == atTop ? (angle.AtEnd ? result.Curve(StemRight).EndPoint : result.Curve(StemRight).StartPoint) : Center(result, RoundRight);
                    Assert.IsTrue((pivot | angle.Pivot) < 1e-7, "the pivot moved");
                }
            }
        }

        [TestMethod]
        public void Modify_angle_of_slots()
        {
            Path slot = Slot();
            ParametricPath pp = ParametricPath.Create(slot);
            for (int i = 0; i < 4; i++)
            {
                if (!(slot.Curve(i) is Line)) continue;
                foreach (bool atEnd in new[] { false, true })
                {
                    ParametricPath.LineAngle angle = pp.GetLineAngle(i, atEnd);
                    Path result = pp.ModifyLineAngle(angle, angle.Value + 0.05);
                    Assert.IsNotNull(result);
                    ParametricPath modified = ParametricPath.Create(result);
                    for (int j = 0; j < 4; j++) Assert.AreEqual(ParametricPath.Joint.Tangential, modified.GetJoint(j));
                    Assert.IsTrue((Center(result, angle.Arc[0]) | Center(slot, angle.Arc[0])) < 1e-7);
                    AssertSameInfiniteLine(slot, result, angle.Reference);
                }
            }
            // parallel lines
            Path parallel = MakePath(MakeLine(0, 0, 20, 0), MakeArc(20, 5, 5, -90, 180), MakeLine(20, 10, 0, 10), MakeArc(0, 5, 5, 90, 180));
            ParametricPath parallelPath = ParametricPath.Create(parallel);
            ParametricPath.LineAngle opening = parallelPath.GetLineAngle(0, true);
            Assert.AreEqual(0.0, opening.Value, 1e-9);
            Path opened = parallelPath.ModifyLineAngle(opening, 0.1);
            Assert.IsNotNull(opened);
            Assert.AreEqual(5.0, Radius(opened, 1), 1e-7);
            Assert.IsTrue(Radius(opened, 3) > 5.5);
        }

        #region paths, which are not planar
        private static Path MakePolyline(bool closed, params double[] xyz)
        {
            GeoPoint[] points = Enumerable.Range(0, xyz.Length / 3).Select(i => new GeoPoint(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2])).ToArray();
            int n = closed ? points.Length : points.Length - 1;
            return MakePath(Enumerable.Range(0, n).Select(i => (ICurve)Line.TwoPoints(points[i], points[(i + 1) % points.Length])).ToArray());
        }
        /// <summary>Along the x-, y-, z- and x-axis</summary>
        private static Path Wire() => MakePolyline(false, 0, 0, 0, 20, 0, 0, 20, 20, 0, 20, 20, 20, 40, 20, 20);
        /// <summary>Along 6 edges of a cube</summary>
        private static Path CubeLoop() => MakePolyline(true, 0, 0, 0, 20, 0, 0, 20, 20, 0, 20, 20, 20, 0, 20, 20, 0, 0, 20);
        /// <summary>The corners are not coplanar and there are no right angles</summary>
        private static Path SkewQuad() => MakePolyline(true, 0, 0, 0, 20, 1, 3, 22, 18, -4, 1, 21, 6);
        private static Path RoundAll(Path path, double radius)
        {
            ParametricPath pp = ParametricPath.Create(path);
            Assert.IsFalse(pp.IsPlanar);
            return pp.RoundCorners(pp.GetCorners(), radius);
        }

        private static void AssertVertices3d(Path path, params double[] xyz)
        {
            Assert.IsNotNull(path, "the modification failed");
            for (int i = 0; i < xyz.Length / 3; i++)
            {
                GeoPoint p = i < path.CurveCount ? path.Curve(i).StartPoint : path.EndPoint;
                Assert.IsTrue((p | new GeoPoint(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2])) < 1e-7, $"vertex {i} is {p.x}, {p.y}, {p.z}");
            }
        }

        /// <summary>Connected, and all arcs are tangential to the lines</summary>
        private static void AssertRounded(Path path, int numberOfArcs, double radius)
        {
            Assert.IsNotNull(path, "the modification failed");
            Assert.AreEqual(numberOfArcs, path.Curves.OfType<Ellipse>().Count());
            for (int i = 0; i < (path.IsClosed ? path.CurveCount : path.CurveCount - 1); i++)
            {
                ICurve curve = path.Curve(i), next = path.Curve((i + 1) % path.CurveCount);
                Assert.IsTrue((curve.EndPoint | next.StartPoint) < 1e-8, $"gap after curve {i}");
                if (curve is Ellipse || next is Ellipse) Assert.AreEqual(1.0, curve.EndDirection.Normalized * next.StartDirection.Normalized, 1e-10, $"curve {i} is not tangential");
            }
            foreach (Ellipse arc in path.Curves.OfType<Ellipse>()) Assert.AreEqual(radius, arc.MajorRadius, 1e-7);
        }

        [TestMethod]
        public void Spatial_round_chamfer_and_remove()
        {
            foreach (Path path in new[] { Wire(), CubeLoop(), SkewQuad() })
            {
                ParametricPath pp = ParametricPath.Create(path);
                int[] corners = pp.GetCorners();
                Assert.AreEqual(path.IsClosed ? path.CurveCount : path.CurveCount - 1, corners.Length);
                Path rounded = pp.RoundCorners(corners, 3);
                AssertRounded(rounded, corners.Length, 3);
                Assert.AreEqual(path.IsClosed, rounded.IsClosed);
                Assert.IsNull(pp.RoundCorners(corners, 100));
                // remove one, then all
                ParametricPath roundedPath = ParametricPath.Create(rounded);
                int arc = Enumerable.Range(0, rounded.CurveCount).First(i => rounded.Curve(i) is Ellipse);
                int[] removable = roundedPath.GetRemovableCurves(arc);
                CollectionAssert.AreEqual(new[] { arc }, removable);
                AssertRounded(roundedPath.RemoveCurves(removable), corners.Length - 1, 3);
                int[] same = roundedPath.GetSameRemovableCurves(arc, out int number);
                Assert.AreEqual(corners.Length, number);
                AssertUnchanged(path, roundedPath.RemoveCurves(same), Enumerable.Range(0, path.CurveCount).ToArray());

                Path chamfered = pp.ChamferCorners(corners, 2, 3);
                Assert.AreEqual(path.CurveCount + corners.Length, chamfered.CurveCount);
                ParametricPath chamferedPath = ParametricPath.Create(chamfered);
                int[] sameChamfer = chamferedPath.GetSameRemovableCurves(1, out number);
                Assert.IsTrue(number > 0);
                Assert.AreEqual(chamfered.CurveCount - number, chamferedPath.RemoveCurves(sameChamfer).CurveCount);
            }
            // the roundings exactly meet: the line between them vanishes
            Path meeting = ParametricPath.Create(Wire()).RoundCorners(new[] { 0, 1 }, 10);
            AssertRounded(meeting, 2, 10);
            Assert.AreEqual(5, meeting.CurveCount);
        }

        [TestMethod]
        public void Spatial_line_length_of_open_path()
        {
            Path path = Wire();
            ParametricPath pp = ParametricPath.Create(path);
            ParametricPath.Telescope telescope = pp.GetTelescope(1, new GeoPoint(20, 5, 0));
            Assert.AreEqual(20, telescope.Value, 1e-9);
            // the shorter part moves
            AssertVertices3d(pp.ModifyTelescope(telescope, 25), 0, -5, 0, 20, -5, 0, 20, 20, 0, 20, 20, 20, 40, 20, 20);
            AssertVertices3d(pp.ModifyTelescope(telescope, 25, ParametricPath.DistanceMode.MoveFirst), 0, 0, 0, 20, 0, 0, 20, 25, 0, 20, 25, 20, 40, 25, 20);
            Path rounded = RoundAll(path, 3);
            pp = ParametricPath.Create(rounded);
            telescope = pp.GetTelescope(2, GeoPoint.Invalid);
            Path longer = pp.ModifyTelescope(telescope, telescope.Value + 5);
            AssertRounded(longer, 3, 3);
            Assert.AreEqual(rounded.Length + 5, longer.Length, 1e-7);
            // the angle of a bend: the rest is rotated
            ParametricPath.Telescope bend = pp.GetTelescope(1, GeoPoint.Invalid);
            Assert.IsTrue(bend.IsBend);
            Path bent = pp.ModifyTelescope(bend, Math.PI / 3);
            AssertRounded(bent, 3, 3);
            Assert.AreEqual(rounded.Length - 3 * Math.PI / 6, bent.Length, 1e-7);
        }

        [TestMethod]
        public void Spatial_line_length_of_closed_path()
        {
            Path loop = CubeLoop();
            ParametricPath pp = ParametricPath.Create(loop);
            // the plane also cuts the opposite edge
            Path longer = pp.ModifyTelescope(pp.GetTelescope(0, new GeoPoint(5, 0, 0)), 30, ParametricPath.DistanceMode.MoveSecond);
            Assert.IsNotNull(longer);
            Assert.AreEqual(30, longer.Curve(0).Length, 1e-9);
            Assert.AreEqual(30, longer.Curve(3).Length, 1e-9);
            Assert.AreEqual(140, longer.Length, 1e-9);
            // which vertices are moved depends on the selected point
            Path quad = MakePolyline(true, 0, 0, 0, 20, 0, 0, 20, 20, 5, 8, 20, 0);
            pp = ParametricPath.Create(quad);
            ParametricPath.Telescope left = pp.GetTelescope(0, new GeoPoint(4, 0, 0)), right = pp.GetTelescope(0, new GeoPoint(12, 0, 0));
            ParametricPath.DistanceMode MoveEnd(ParametricPath.Telescope t) => t.SecondAtEnd ? ParametricPath.DistanceMode.MoveSecond : ParametricPath.DistanceMode.MoveFirst;
            AssertVertices3d(pp.ModifyTelescope(left, 25, MoveEnd(left)), 0, 0, 0, 25, 0, 0, 25, 20, 5, 13, 20, 0);
            AssertVertices3d(pp.ModifyTelescope(right, 25, MoveEnd(right)), 0, 0, 0, 25, 0, 0, 25, 20, 5, 8, 20, 0);
            // the roundings are still tangential, although some lines change their direction
            Path rounded = RoundAll(SkewQuad(), 3);
            pp = ParametricPath.Create(rounded);
            for (int i = 0; i < rounded.CurveCount; i++)
            {
                if (!(rounded.Curve(i) is Line line)) continue;
                ParametricPath.Telescope telescope = pp.GetTelescope(i, line.PointAt(0.3));
                Assert.IsNotNull(telescope);
                Path result = pp.ModifyTelescope(telescope, telescope.Value + 4);
                AssertRounded(result, 4, 3);
                Assert.IsNull(pp.ModifyTelescope(telescope, -1));
            }
            Assert.IsNull(pp.GetTelescope(Enumerable.Range(0, rounded.CurveCount).First(i => rounded.Curve(i) is Ellipse), GeoPoint.Invalid));
        }

        [TestMethod]
        public void Spatial_distance_of_parallel_lines()
        {
            Path wire = RoundAll(Wire(), 3);
            ParametricPath pp = ParametricPath.Create(wire);
            // the first and the last line: 20 in y and in z
            Assert.AreEqual(Math.Sqrt(800), pp.GetDistance(0, 6), 1e-9);
            Path result = pp.ModifyDistance(0, 6, 2 * Math.Sqrt(800));
            AssertRounded(result, 3, 3);
            Assert.AreEqual(2 * Math.Sqrt(800), ParametricPath.Create(result).GetDistance(0, 6), 1e-9);
            Assert.IsTrue((result.EndPoint | new GeoPoint(40, 40, 40)) < 1e-7);
            Assert.IsTrue((result.StartPoint | wire.StartPoint) < 1e-9);
            // the loop: the opposite edges of the cube
            ParametricPath loop = ParametricPath.Create(CubeLoop());
            Path moved = loop.ModifyDistance(0, 3, 2 * Math.Sqrt(800), ParametricPath.DistanceMode.Symmetric);
            Assert.IsNotNull(moved);
            for (int i = 0; i < 6; i++) Assert.IsTrue(Precision.SameDirection(loop.Path.Curve(i).StartDirection, moved.Curve(i).StartDirection, false));
            Assert.IsTrue(loop.GetDistanceProposals(0).Count > 0);
        }

        [TestMethod]
        public void Spatial_radius()
        {
            foreach (Path path in new[] { RoundAll(Wire(), 3), RoundAll(CubeLoop(), 3), RoundAll(SkewQuad(), 3) })
            {
                ParametricPath pp = ParametricPath.Create(path);
                int arc = Enumerable.Range(0, path.CurveCount).First(i => path.Curve(i) is Ellipse);
                Assert.IsTrue(pp.IsCorner(arc));
                int[] all = pp.GetArcsWithSameRadius(arc);
                AssertRounded(pp.ModifyRadius(all, 4, false), all.Length, 4);
                Assert.IsNull(pp.ModifyRadius(all, 15, false));
                Path single = pp.ModifyRadius(new[] { arc }, 4, false);
                Assert.AreEqual(4.0, Radius(single, arc), 1e-9);
                bool possible = pp.CanModifyRadius(new[] { arc }, true, out bool centerMoves);
                // four lines with fixed directions in space can only be scaled
                Assert.AreEqual(path.CurveCount != 8, possible);
                if (!possible) continue;
                Assert.IsFalse(centerMoves);
                Path fixedCenter = pp.ModifyRadius(new[] { arc }, 4, true);
                Assert.AreEqual(4.0, Radius(fixedCenter, arc), 1e-7);
                Assert.IsTrue((Center(path, arc) | Center(fixedCenter, arc)) < 1e-7);
            }
        }

        [TestMethod]
        public void Spatial_half_circle_and_cove()
        {
            Path hairpin = MakePath(MakeLine(0, 0, 20, 0), MakeArc(20, 5, 5, -90, 180), MakeLine(20, 10, 0, 10), Line.TwoPoints(new GeoPoint(0, 10, 0), new GeoPoint(0, 10, 10)));
            ParametricPath pp = ParametricPath.Create(hairpin);
            Assert.IsFalse(pp.IsPlanar);
            Path wider = pp.ModifyDistance(0, 2, 14);
            Assert.AreEqual(7.0, Radius(wider, 1), 1e-9);
            AssertVertices3d(wider, 0, 0, 0, 20, 0, 0, 20, 14, 0, 0, 14, 0, 0, 14, 10);
            Path radius = pp.ModifyRadius(new[] { 1 }, 7, true);
            AssertVertices3d(radius, 0, -2, 0, 20, -2, 0, 20, 12, 0, 0, 12, 0, 0, 12, 10);
            AssertVertices3d(pp.ModifyTelescope(pp.GetTelescope(2, GeoPoint.Invalid), 30), 0, 0, 0, 20, 0, 0, 20, 10, 0, -10, 10, 0, -10, 10, 10);
            // a cove in the corner (20, 0)
            Path cove = MakePath(MakeLine(0, 0, 17, 0), MakeArc(20, 0, 3, 180, -90), MakeLine(20, 3, 20, 20), Line.TwoPoints(new GeoPoint(20, 20, 0), new GeoPoint(20, 20, 10)));
            pp = ParametricPath.Create(cove);
            Path larger = pp.ModifyRadius(new[] { 1 }, 5, false);
            AssertVertices3d(larger, 0, 0, 0, 15, 0, 0, 20, 5, 0, 20, 20, 0, 20, 20, 10);
            Path dragged = pp.MoveVertex(3, new GeoPoint(25, 22, 1));
            Assert.IsNotNull(dragged);
            Assert.IsTrue((Center(dragged, 1) | new GeoPoint(25, 0, 1)) < 1e-7);
        }

        [TestMethod]
        public void Spatial_line_angle()
        {
            Path wire = Wire();
            ParametricPath pp = ParametricPath.Create(wire);
            // the rest of the path is also rotated
            ParametricPath.LineAngle angle = pp.GetLineAngle(1, new GeoPoint(20, 2, 0));
            Assert.AreEqual(0, angle.Reference);
            Assert.AreEqual(Math.PI / 2, angle.Value, 1e-9);
            Path result = pp.ModifyLineAngle(angle, Math.PI / 3);
            double s = 20 * Math.Sqrt(0.75);
            AssertVertices3d(result, 0, 0, 0, 20, 0, 0, 10, s, 0, 10, s, 20);
            Assert.AreEqual(wire.Length, result.Length, 1e-9);
            foreach (Path rounded in new[] { RoundAll(Wire(), 3), RoundAll(CubeLoop(), 3), RoundAll(SkewQuad(), 3) })
            {
                pp = ParametricPath.Create(rounded);
                for (int i = 0; i < rounded.CurveCount; i++)
                {
                    foreach (bool atEnd in new[] { false, true })
                    {
                        angle = pp.GetLineAngle(i, atEnd);
                        if (angle == null) continue;
                        foreach (double change in new[] { -0.1, 0.1 })
                        {
                            result = pp.ModifyLineAngle(angle, angle.Value + change);
                            AssertRounded(result, rounded.Curves.OfType<Ellipse>().Count(), 3);
                            Assert.AreEqual(angle.Value + change, ParametricPath.Create(result).GetLineAngle(i, atEnd).Value, 1e-7);
                            Assert.IsTrue((Center(result, angle.Arc[0]) | angle.Pivot) < 1e-7);
                        }
                    }
                }
            }
        }

        [TestMethod]
        public void Spatial_move_vertex()
        {
            // right angles are preserved, as far as possible the vertices slide along the lines
            AssertVertices3d(ParametricPath.Create(Wire()).MoveVertex(2, new GeoPoint(23, 24, 5)), 0, 0, 5, 23, 0, 5, 23, 24, 5, 23, 24, 20, 40, 24, 20);
            AssertVertices3d(ParametricPath.Create(Wire()).MoveVertex(4, new GeoPoint(45, 25, 26)), 0, 0, 0, 20, 0, 0, 20, 25, 0, 20, 25, 26, 45, 25, 26);
            AssertVertices3d(ParametricPath.Create(CubeLoop()).MoveVertex(1, new GeoPoint(25, 1, 2)), 0, 1, 2, 25, 1, 2, 25, 20, 2, 25, 20, 20, 0, 20, 20, 0, 1, 20);
            // no right angles: the other vertices are fixed
            Path quad = SkewQuad();
            AssertVertices3d(ParametricPath.Create(quad).MoveVertex(1, new GeoPoint(25, 0, 0)), 0, 0, 0, 25, 0, 0, 22, 18, -4, 1, 21, 6);
            // the contact point of a rounding
            foreach (Path rounded in new[] { RoundAll(Wire(), 3), RoundAll(SkewQuad(), 3), RoundAll(CubeLoop(), 3) })
            {
                ParametricPath pp = ParametricPath.Create(rounded);
                for (int i = 0; i < rounded.CurveCount; i++)
                {
                    GeoPoint target = Vertex(rounded, i) + new GeoVector(0.7, -0.5, 0.6);
                    Path result = pp.MoveVertex(i, target);
                    AssertRounded(result, rounded.Curves.OfType<Ellipse>().Count(), 3);
                    Assert.IsTrue((Vertex(result, i) | target) < 1e-7);
                }
            }
        }

        [TestMethod]
        public void Spatial_divided_curves_and_closest_curve()
        {
            Path divided = MakePolyline(true, 0, 0, 0, 8, 0, 0, 20, 0, 0, 22, 18, -4, 1, 21, 6);
            ParametricPath pp = ParametricPath.Create(divided);
            Assert.AreEqual(4, pp.GetCorners().Length);
            Path result = pp.MoveVertex(2, new GeoPoint(20, 10, 10));
            Assert.IsNotNull(result);
            Assert.IsTrue(Geometry.DistPL(result.Curve(0).EndPoint, result.Curve(0).StartPoint, result.Curve(1).EndPoint) < 1e-9);
            ParametricPath.Telescope telescope = pp.GetTelescope(0, new GeoPoint(4, 0, 0));
            Assert.AreEqual(20, telescope.Value, 1e-9);
            Assert.AreEqual(25, pp.ModifyTelescope(telescope, 25).Curve(0).Length + pp.ModifyTelescope(telescope, 25).Curve(1).Length, 1e-9);

            pp = ParametricPath.Create(RoundAll(Wire(), 3));
            Assert.AreEqual(2, pp.GetClosestCurve(new Axis(new GeoPoint(100, 10, 0.1), GeoVector.XAxis), out GeoPoint point));
            Assert.IsTrue((point | new GeoPoint(20, 10, 0)) < 1e-6);
            Assert.AreEqual(1, pp.GetClosestCurve(new GeoPoint(20, 0, 0)));
            Assert.IsNull(pp.GetBand(0, GeoPoint.Invalid));
        }
        #endregion

        #region polylines
        private static Polyline MakePolylineObject(bool closed, params GeoPoint[] points)
        {
            Polyline res = Polyline.Construct();
            res.SetPoints(points, closed);
            return res;
        }

        [TestMethod]
        public void Polyline_ToPath()
        {
            GeoPoint[] points = { new GeoPoint(0, 0, 0), new GeoPoint(40, 0, 0), new GeoPoint(40, 20, 0), new GeoPoint(0, 20, 5) };
            foreach (bool closed in new[] { false, true })
            {
                Polyline polyline = MakePolylineObject(closed, points);
                polyline.Layer = new CADability.Attribute.Layer("test");
                polyline.ColorDef = new CADability.Attribute.ColorDef("red", CADability.Substitutes.Color.Red);
                polyline.UserData.Add("key", "value");
                Path path = polyline.ToPath();
                Assert.AreEqual(closed ? 4 : 3, path.CurveCount);
                Assert.AreEqual(closed, path.IsClosed);
                Assert.IsTrue(path.Curves.All(c => c is Line));
                for (int i = 0; i < path.CurveCount; i++) Assert.IsTrue((path.Curve(i).StartPoint | points[i]) < 1e-12);
                Assert.IsTrue((path.EndPoint | points[closed ? 0 : 3]) < 1e-12);
                Assert.AreSame(polyline.Layer, path.Layer);
                Assert.AreSame(polyline.ColorDef, path.ColorDef);
                Assert.AreEqual("value", path.UserData["key"]);
            }
        }

        [TestMethod]
        public void Polyline_ToPath_SkipsEmptyLines()
        {
            Polyline polyline = MakePolylineObject(true, new GeoPoint(0, 0, 0), new GeoPoint(40, 0, 0), new GeoPoint(40, 20, 0));
            polyline.InsertPoint(1, new GeoPoint(40, 0, 0));
            Path path = polyline.ToPath();
            Assert.AreEqual(3, path.CurveCount);
            Assert.IsTrue(path.IsClosed);
        }

        /// <summary>A modified polyline is replaced by a path. This is a single step for undo and redo</summary>
        [TestMethod]
        public void Polyline_ReplacedByPath_Undo()
        {
            Project project = Project.CreateSimpleProject();
            Model model = project.GetActiveModel();
            Polyline polyline = MakePolylineObject(true, new GeoPoint(0, 0, 0), new GeoPoint(40, 0, 0), new GeoPoint(40, 20, 0), new GeoPoint(0, 20, 0));
            model.Add(polyline);
            ParametricPath pp = ParametricPath.Create(polyline.ToPath());
            Path rounded = pp.RoundCorners(pp.GetCorners(), 5);
            Path path = polyline.ToPath();
            using (project.Undo.UndoFrame)
            {
                model.Remove(polyline);
                model.Add(path);
                path.CopyGeometry(rounded);
            }
            Assert.AreEqual(8, model.AllObjects.OfType<Path>().Single().CurveCount);
            project.Undo.UndoLastStep();
            Assert.AreSame(polyline, model.AllObjects.Single());
            Assert.AreEqual(4, polyline.PointCount);
            Assert.IsNull(path.Owner as Model);
            project.Undo.RedoLastStep();
            Assert.AreSame(path, model.AllObjects.Single());
            Assert.AreEqual(8, path.CurveCount);
        }
        #endregion

        #region connected curves
        private static Polyline MakePolyline(params GeoPoint[] points)
        {
            Polyline polyline = Polyline.Construct();
            polyline.SetPoints(points, false);
            return polyline;
        }

        [TestMethod]
        public void ConnectedCurvesMakeAClosedPath()
        {   // a rectangle 40 x 20 with a rounded corner, the curves are neither ordered nor oriented
            Line bottom = MakeLine(0, 0, 40, 0);
            Line right = MakeLine(40, 15, 40, 0);
            Ellipse arc = MakeArc(35, 15, 5, 0, 90);
            Polyline rest = MakePolyline(new GeoPoint(0, 0), new GeoPoint(0, 20), new GeoPoint(35, 20));
            Line unconnected = MakeLine(100, 0, 100, 50);
            ICurve[] all = { rest, unconnected, arc, bottom, right };

            foreach (ICurve start in new ICurve[] { bottom, right, arc, rest })
            {
                CurveChain chain = CurveChain.Create(start, all);
                Assert.IsNotNull(chain);
                Assert.IsTrue(chain.Path.IsClosed);
                Assert.AreEqual(5, chain.Path.CurveCount);
                Assert.AreEqual(4, chain.Members.Count);
                Assert.IsFalse(chain.Members.Contains(unconnected));
                Assert.AreEqual(start == rest ? 2 : 1, chain.IndexCount);
                Assert.AreEqual(0.0, chain.Path.Curve(chain.FirstIndex).StartPoint | start.StartPoint, 1e-9);
                Assert.AreEqual(0.0, chain.Path.Curve(chain.FirstIndex + chain.IndexCount - 1).EndPoint | start.EndPoint, 1e-9);
                Assert.IsNotNull(ParametricPath.Create(chain.Path));
            }
            Assert.AreEqual(0.0, right.StartPoint | new GeoPoint(40, 15), 1e-9, "the original curves must not change");
            Assert.IsNull(CurveChain.Create(unconnected, all));
        }

        [TestMethod]
        public void ConnectedCurvesMakeAnOpenPath()
        {
            Line first = MakeLine(0, 10, 0, 0), middle = MakeLine(0, 0, 40, 0), last = MakeLine(40, 25, 40, 0);
            CurveChain chain = CurveChain.Create(middle, new ICurve[] { last, first });
            CollectionAssert.AreEqual(new ICurve[] { first, middle, last }, chain.Members.ToArray());
            Assert.AreEqual(1, chain.FirstIndex);
            Assert.IsFalse(chain.Path.IsClosed);
            Assert.AreEqual(75.0, chain.Path.Length, 1e-9);
            // connected at one end only
            Assert.AreEqual(2, CurveChain.Create(first, new ICurve[] { middle }).Path.CurveCount);

            Path rounded = ParametricPath.Create(chain.Path).RoundCorners(new[] { 0, 1 }, 5);
            Assert.AreEqual(5, rounded.CurveCount);
        }

        [TestMethod]
        public void AmbiguousConnectionsMakeNoPath()
        {
            Line first = MakeLine(0, 0, 40, 0), second = MakeLine(40, 0, 40, 20), third = MakeLine(40, 20, 0, 20);
            Line branch = MakeLine(40, 20, 80, 20);
            Assert.IsNotNull(CurveChain.Create(first, new ICurve[] { second, third }));
            foreach (Line start in new[] { first, second, third, branch })
            {
                Assert.IsNull(CurveChain.Create(start, new ICurve[] { first, second, third, branch }));
            }
            // a closed curve through the common point is no branch
            Ellipse circle = MakeArc(45, 0, 5, 180, 360);
            Assert.AreEqual(3, CurveChain.Create(first, new ICurve[] { second, third, circle }).Members.Count);
            Assert.IsNull(CurveChain.Create(circle, new ICurve[] { first }));
        }

        /// <summary>A view without any functionality. Without a ProjectedModel all layers are visible.</summary>
        public class EmptyView : System.Reflection.DispatchProxy
        {
            protected override object? Invoke(System.Reflection.MethodInfo? targetMethod, object?[]? args) => null;
        }

        /// <summary>
        /// Modifying one of several connected curves replaces them by a path in a single undo step. PathTarget is internal, so it is used via reflection.
        /// </summary>
        [TestMethod]
        public void ModifiedConnectedCurvesAreReplacedByAPath()
        {
            Project project = Project.CreateSimpleProject();
            Model model = project.GetActiveModel();
            Line first = MakeLine(0, 10, 0, 0), middle = MakeLine(0, 0, 40, 0), last = MakeLine(40, 25, 40, 0);
            Line unconnected = MakeLine(100, 0, 100, 50);
            foreach (Line line in new[] { first, middle, last, unconnected }) model.Add(line);
            project.Undo.Clear();

            Type type = typeof(ShapeIt.BRepRunner).Assembly.GetType("ShapeIt.PathTarget")!;
            object? Create(IGeoObject geoObject, bool connect) => type.GetMethod("Create")!.Invoke(null,
                new object?[] { geoObject, connect ? System.Reflection.DispatchProxy.Create<IView, EmptyView>() : null });
            ParametricPath? GetPath(object target) => (ParametricPath?)type.GetMethod("CreateParametricPath")!.Invoke(target, null);
            IGeoObject Current(IGeoObject geoObject) => (IGeoObject)type.GetMethod("Current")!.Invoke(null, new object[] { geoObject })!;

            Assert.IsNull(Create(middle, false), "only when a single line is selected");
            Assert.IsNull(GetPath(Create(unconnected, true)!));
            object target = Create(middle, true)!;
            Path rounded = GetPath(target)!.RoundCorners(new[] { 0, 1 }, 5);
            type.GetMethod("Apply")!.Invoke(target, new object[] { rounded, project });

            void AssertReplaced()
            {
                Assert.AreEqual(2, model.Count);
                Path path = model.OfType<Path>().Single();
                Assert.AreEqual(5, path.CurveCount);
                foreach (Line line in new[] { first, middle, last }) Assert.AreSame(path, Current(line));
            }
            AssertReplaced();
            Path replacing = model.OfType<Path>().Single();
            Assert.IsTrue(project.Undo.UndoLastStep());
            Assert.AreEqual(4, model.Count);
            Assert.AreSame(middle, Current(replacing));
            Assert.AreEqual(3, GetPath(Create(middle, true)!)!.Count);
            Assert.IsFalse(project.Undo.CanUndo(), "must be a single undo step");
            Assert.IsTrue(project.Undo.RedoLastStep());
            AssertReplaced();
        }
        #endregion
    }
}
