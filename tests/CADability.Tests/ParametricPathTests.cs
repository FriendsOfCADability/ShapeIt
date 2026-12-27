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
    }
}
