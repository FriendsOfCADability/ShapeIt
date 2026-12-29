using CADability;
using CADability.Attribute;
using CADability.GeoObject;
using Microsoft.VisualStudio.TestTools.UnitTesting;
using ShapeIt;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using Feature = ShapeIt.ObjectDistanceAction.Feature;
using Path = CADability.GeoObject.Path;
using Point = CADability.GeoObject.Point;
using Mode = ShapeIt.ObjectDistanceAction.Mode;

namespace CADability.Tests
{
    /// <summary>
    /// Tests for the "Distance" action: the connection between two clicked features, where each feature has its own touching
    /// point, and the movement of the objects.
    /// </summary>
    [TestClass]
    public class ObjectDistanceActionTests
    {
        private const double tol = 1e-7;

        private static Face CylinderFace(Solid cylinder) => cylinder.Shells[0].Faces.First(f => f.Surface is ICylinder);

        private static Solid Cylinder(double x, double y, double radius)
        {
            return Make3D.MakeCylinder(new GeoPoint(x, y, 0), radius * GeoVector.XAxis, 10 * GeoVector.ZAxis);
        }

        private static Ellipse Circle(GeoPoint center, GeoVector normal, double radius)
        {
            Ellipse e = Ellipse.Construct();
            e.SetCirclePlaneCenterRadius(new Plane(center, normal), center, radius);
            return e;
        }

        private static void AssertPoint(GeoPoint expected, GeoPoint actual)
        {
            Assert.IsTrue(actual.IsValid, "invalid point");
            Assert.AreEqual(0.0, expected | actual, tol, $"expected {expected}, got {actual}");
        }

        [TestMethod]
        public void Cylinders_ClickedSidesDetermineTheDistance()
        {   // the touching points are up to 80° away from the connection
            Face c1 = CylinderFace(Cylinder(0, 0, 1)), c2 = CylinderFace(Cylinder(10, 0, 2));
            foreach (double s1 in new[] { 1.0, -1.0 })
                foreach (double s2 in new[] { 1.0, -1.0 })
                {
                    double a = 80.0 / 180.0 * Math.PI;
                    GeoPoint t1 = new GeoPoint(s1 * Math.Cos(a), Math.Sin(a), 3), t2 = new GeoPoint(10 + 2 * s2 * Math.Cos(a), -2 * Math.Sin(a), 7);
                    DistanceResult res = DistanceCalculator.CalculateTouched(c1, t1, c2, t2);
                    AssertPoint(new GeoPoint(s1, 0, 5), res.StartPoint);
                    AssertPoint(new GeoPoint(10 + 2 * s2, 0, 5), res.EndPoint);
                }
        }

        [TestMethod]
        public void Circles_ClickedSidesDetermineTheDistance()
        {   // solved numerically, in planes with different height
            Ellipse c1 = Circle(GeoPoint.Origin, GeoVector.ZAxis, 1), c2 = Circle(new GeoPoint(10, 0, 4), GeoVector.ZAxis, 2);
            foreach (double s1 in new[] { 1.0, -1.0 })
                foreach (double s2 in new[] { 1.0, -1.0 })
                {
                    double a = 70.0 / 180.0 * Math.PI;
                    GeoPoint t1 = new GeoPoint(s1 * Math.Cos(a), Math.Sin(a), 0), t2 = new GeoPoint(10 + 2 * s2 * Math.Cos(a), 2 * Math.Sin(a), 4);
                    DistanceResult res = DistanceCalculator.CalculateTouched(c1, t1, c2, t2);
                    AssertPoint(new GeoPoint(s1, 0, 0), res.StartPoint);
                    AssertPoint(new GeoPoint(10 + 2 * s2, 0, 4), res.EndPoint);
                }
        }

        [TestMethod]
        public void ConcentricCircles_WallThicknessAtTheClickedPosition()
        {   // infinitely many solutions
            DistanceResult res = DistanceCalculator.CalculateTouched(Circle(GeoPoint.Origin, GeoVector.ZAxis, 3), new GeoPoint(0, 3, 0),
                Circle(GeoPoint.Origin, GeoVector.ZAxis, 5), new GeoPoint(0, 5, 0));
            AssertPoint(new GeoPoint(0, 3, 0), res.StartPoint);
            AssertPoint(new GeoPoint(0, 5, 0), res.EndPoint);
        }

        [TestMethod]
        public void PointToCurve_ClickedSide()
        {
            GeoPoint p = new GeoPoint(10, 0, 0);
            Ellipse circle = Circle(GeoPoint.Origin, GeoVector.ZAxis, 2);
            AssertPoint(new GeoPoint(2, 0, 0), DistanceCalculator.CalculateTouched(p, p, circle, new GeoPoint(1, 1.5, 0)).EndPoint);
            AssertPoint(new GeoPoint(-2, 0, 0), DistanceCalculator.CalculateTouched(p, p, circle, new GeoPoint(-1, 1.5, 0)).EndPoint);
            // from the center every direction is possible
            AssertPoint(new GeoPoint(0, 2, 0), DistanceCalculator.CalculateTouched(GeoPoint.Origin, GeoPoint.Origin, circle, new GeoPoint(0, 2, 0)).EndPoint);
        }

        [TestMethod]
        public void CircleToCylinder()
        {
            Face cylinder = CylinderFace(Cylinder(0, 0, 2));
            Ellipse circle = Circle(new GeoPoint(10, 0, 4), GeoVector.ZAxis, 3);
            DistanceResult res = DistanceCalculator.CalculateTouched(cylinder, new GeoPoint(1, Math.Sqrt(3), 1), circle, new GeoPoint(7.5, 1, 4));
            AssertPoint(new GeoPoint(2, 0, 4), res.StartPoint);
            AssertPoint(new GeoPoint(7, 0, 4), res.EndPoint);
        }

        [TestMethod]
        public void SplineAndCurvedFaces_ConnectionIsPerpendicular()
        {
            BSpline spline = BSpline.Construct();
            spline.ThroughPoints(new[] { new GeoPoint(-10, 12, 3), new GeoPoint(0, 9, 5), new GeoPoint(10, 13, 6) }, 3, false);
            Face cylinder = CylinderFace(Cylinder(0, 0, 2));
            Face torus = Make3D.MakeTorus(GeoPoint.Origin, GeoVector.ZAxis, 5, 1).Shells[0].Faces.First(f => f.Surface is ToroidalSurface);
            foreach (Face face in new[] { cylinder, torus })
            {
                GeoPoint onFace = face.Surface.PointAt(face.Surface.PositionOf(new GeoPoint(0, 8, 1)));
                DistanceResult res = DistanceCalculator.CalculateTouched(spline, new GeoPoint(0, 9, 5), face, onFace);
                Assert.IsTrue(res.IsValid);
                ICurve curve = spline;
                double t = curve.PositionOf(res.StartPoint);
                Assert.AreEqual(0.0, curve.PointAt(t) | res.StartPoint, 1e-6);
                Assert.AreEqual(0.0, res.Direction * curve.DirectionAt(t).Normalized, 1e-6);
                GeoVector normal = face.Surface.GetNormal(face.Surface.PositionOf(res.EndPoint));
                Assert.AreEqual(0.0, (res.Direction ^ normal.Normalized).Length, 1e-6);
            }
        }

        [TestMethod]
        public void IntersectingObjects_AreInvalid()
        {
            Solid box = Make3D.MakeBox(GeoPoint.Origin, 10 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis);
            Face top = box.Shells[0].Faces.First(f => f.Surface is PlaneSurface ps && Precision.IsPointOnPlane(new GeoPoint(5, 5, 10), ps.Plane));
            Line crossing = Line.TwoPoints(new GeoPoint(5, 5, 0), new GeoPoint(6, 5, 20));
            Assert.IsFalse(DistanceCalculator.CalculateTouched(crossing, new GeoPoint(6, 5, 20), top, new GeoPoint(5, 5, 10)).IsValid);
        }

        [TestMethod]
        public void TouchingFaces_DirectionSeparatesTheObjects()
        {
            Solid lower = Make3D.MakeBox(GeoPoint.Origin, 10 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis);
            Solid upper = Make3D.MakeBox(new GeoPoint(0, 0, 10), 10 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis);
            Plane contact = new Plane(new GeoPoint(0, 0, 10), GeoVector.ZAxis);
            Face FaceInContact(Solid s) => s.Shells[0].Faces.First(f => f.Surface is PlaneSurface ps && Precision.IsEqual(ps.Plane, contact));
            GeoPoint t = new GeoPoint(5, 5, 10);
            DistanceResult up = DistanceCalculator.CalculateTouched(FaceInContact(lower), t, FaceInContact(upper), t);
            DistanceResult down = DistanceCalculator.CalculateTouched(FaceInContact(upper), t, FaceInContact(lower), t);
            Assert.AreEqual(1.0, up.Direction.z, tol);
            Assert.AreEqual(-1.0, down.Direction.z, tol);
            DistanceResult pointFirst = DistanceCalculator.CalculateTouched(t, t, FaceInContact(lower), t);
            Assert.AreEqual(-1.0, pointFirst.Direction.z, tol);
        }

        [TestMethod]
        public void Modes_MoveTheExpectedObjects_AndSetTheDistance()
        {
            foreach (Mode mode in new[] { Mode.Forward, Mode.Symmetric, Mode.Backward })
            {
                Project project = Project.CreateSimpleProject();
                Model model = project.GetActiveModel();
                Solid s1 = Cylinder(0, 0, 1), s2 = Cylinder(10, 0, 2);
                model.Add(s1);
                model.Add(s2);
                Feature f1 = new Feature(CylinderFace(s1), ObjectDistanceAction.ModelObject(CylinderFace(s1), new Face[0]), new GeoPoint(1, 0, 5));
                Feature f2 = new Feature(CylinderFace(s2), ObjectDistanceAction.ModelObject(CylinderFace(s2), new Face[0]), new GeoPoint(8, 0, 5));
                Assert.AreSame(s1, f1.Owner);
                Assert.AreSame(s2, f2.Owner);
                DistanceResult measured = ObjectDistanceAction.Measure(f1, f2);
                Assert.AreEqual(7.0, measured.Length, tol);
                ObjectDistanceAction.Apply(f1, f2, ObjectDistanceAction.Offsets(measured, 11.0, mode), project);
                double x1 = ((ICylinder)CylinderFace(s1).Surface).Axis.Location.x, x2 = ((ICylinder)CylinderFace(s2).Surface).Axis.Location.x;
                Assert.AreEqual(mode == Mode.Forward ? 0.0 : mode == Mode.Symmetric ? -2.0 : -4.0, x1, tol);
                Assert.AreEqual(mode == Mode.Forward ? 14.0 : mode == Mode.Symmetric ? 12.0 : 10.0, x2, tol);
                project.Undo.UndoLastStep(); // a single step for both objects
                Assert.AreEqual(0.0, ((ICylinder)CylinderFace(s1).Surface).Axis.Location.x, tol);
                Assert.AreEqual(10.0, ((ICylinder)CylinderFace(s2).Surface).Axis.Location.x, tol);
            }
        }

        [TestMethod]
        public void MoreObjects_AreMovedWithTheirSide()
        {
            foreach (Mode mode in new[] { Mode.Forward, Mode.Symmetric, Mode.Backward })
            {
                Project project = Project.CreateSimpleProject();
                Model model = project.GetActiveModel();
                Solid s1 = Cylinder(0, 0, 1), s2 = Cylinder(10, 0, 2);
                Point p1 = Point.Construct(), p2 = Point.Construct(), unrelated = Point.Construct();
                Path path = Path.Construct();
                path.Set(new ICurve[] { Line.TwoPoints(new GeoPoint(0, 5, 0), new GeoPoint(5, 5, 0)), Line.TwoPoints(new GeoPoint(5, 5, 0), new GeoPoint(5, 9, 0)) });
                foreach (IGeoObject go in new IGeoObject[] { s1, s2, p1, p2, unrelated, path }) model.Add(go);
                Feature f1 = new Feature(CylinderFace(s1), s1, new GeoPoint(1, 0, 5)), f2 = new Feature(CylinderFace(s2), s2, new GeoPoint(8, 0, 5));
                // the owners of the features and objects given twice must not be moved twice
                ObjectDistanceAction.Apply(f1, f2, ObjectDistanceAction.Offsets(ObjectDistanceAction.Measure(f1, f2), 11.0, mode), project,
                    new IGeoObject[] { p1, s1, s2 }, new IGeoObject[] { p2, path, p2, s1 });
                double dx1 = mode == Mode.Forward ? 0.0 : mode == Mode.Symmetric ? -2.0 : -4.0;
                AssertPoint(new GeoPoint(dx1, 0, 0), p1.Location);
                Assert.AreEqual(dx1, ((ICylinder)CylinderFace(s1).Surface).Axis.Location.x, tol);
                AssertPoint(new GeoPoint(dx1 + 4, 0, 0), p2.Location);
                AssertPoint(new GeoPoint(dx1 + 4, 5, 0), path.StartPoint);
                Assert.AreEqual(dx1 + 14, ((ICylinder)CylinderFace(s2).Surface).Axis.Location.x, tol);
                AssertPoint(GeoPoint.Origin, unrelated.Location);
                project.Undo.UndoLastStep(); // a single step for all objects
                AssertPoint(GeoPoint.Origin, p1.Location);
                AssertPoint(GeoPoint.Origin, p2.Location);
                AssertPoint(new GeoPoint(0, 5, 0), path.StartPoint);
            }
        }

        [TestMethod]
        public void MoreObjects_ClickAddsRemovesAndChangesTheSide()
        {
            Point a = Point.Construct(), b = Point.Construct();
            List<IGeoObject> first = new List<IGeoObject>(), second = new List<IGeoObject>();
            ObjectDistanceAction.Toggle(a, first, second);
            ObjectDistanceAction.Toggle(b, first, second);
            ObjectDistanceAction.Toggle(a, second, first);
            CollectionAssert.AreEqual(new[] { b }, first);
            CollectionAssert.AreEqual(new[] { a }, second);
            ObjectDistanceAction.Toggle(a, second, first);
            Assert.AreEqual(0, second.Count);
        }

        [TestMethod]
        public void FeaturesOfTheSameObject_AreRejected()
        {
            Project project = Project.CreateSimpleProject();
            Solid box = Make3D.MakeBox(GeoPoint.Origin, 10 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis);
            project.GetActiveModel().Add(box);
            Vertex v = box.Shells[0].Vertices[0];
            Edge e = box.Shells[0].Edges.First(ed => ed.Vertex1 != v && ed.Vertex2 != v);
            Assert.AreSame(box, ObjectDistanceAction.ModelObject(v, new Face[0]));
            Assert.AreSame(box, ObjectDistanceAction.ModelObject(e, new Face[0]));
            Assert.IsFalse(ObjectDistanceAction.Measure(new Feature(v, box, v.Position), new Feature(e, box, e.Curve3D.PointAt(0.5))).IsValid);
        }

        [TestMethod]
        public void Path_ClickedSegmentIsMeasured()
        {
            Polyline polyline = Polyline.Construct();
            polyline.SetPoints(new[] { GeoPoint.Origin, new GeoPoint(10, 0, 0), new GeoPoint(10, 10, 0) }, false);
            Path path = Path.Construct();
            path.Set(new ICurve[] { Line.TwoPoints(GeoPoint.Origin, new GeoPoint(10, 0, 0)), Line.TwoPoints(new GeoPoint(10, 0, 0), new GeoPoint(10, 10, 0)) });
            foreach (IGeoObject curve in new IGeoObject[] { polyline, path })
            {
                Model model = new Model();
                model.Add(curve);
                Feature feature = Pick(model, new GeoPoint(10.1, 5, 0), -GeoVector.ZAxis, GeoVector.YAxis).First();
                AssertPoint(new GeoPoint(10, 5, 0), feature.TouchingPoint);
                Assert.AreSame(curve, feature.Owner);
                Assert.IsInstanceOfType(feature.Measured, typeof(Line));
                AssertPoint(new GeoPoint(10, 0, 0), ((Line)feature.Measured).StartPoint);
            }
        }

        /// <summary>
        /// While the distance is changed, the whole path is displayed like the clicked segment, not as a transparent shadow
        /// </summary>
        [TestMethod]
        public void Preview_ShowsTheWholePath()
        {
            Path path = Path.Construct();
            path.Set(new ICurve[] { Line.TwoPoints(GeoPoint.Origin, new GeoPoint(10, 0, 0)), Line.TwoPoints(new GeoPoint(10, 0, 0), new GeoPoint(10, 10, 0)) });
            GeoObjectList highlighted = new GeoObjectList(), shadows = new GeoObjectList();
            ObjectDistanceAction.AddMovedObject(path, ModOp.Translate(0, 0, 5), highlighted, shadows);
            Assert.AreEqual(1, highlighted.Count);
            Assert.AreEqual(0, shadows.Count);
            Path moved = (Path)highlighted[0];
            Assert.AreEqual(2, moved.CurveCount);
            AssertPoint(new GeoPoint(0, 0, 5), moved.StartPoint);
            AssertPoint(new GeoPoint(10, 10, 5), moved.EndPoint);
            AssertPoint(GeoPoint.Origin, path.StartPoint); // the original is not changed

            ObjectDistanceAction.AddMovedObject(Cylinder(0, 0, 5), ModOp.Translate(0, 0, 5), highlighted, shadows);
            Assert.AreEqual(1, highlighted.Count);
            Assert.AreEqual(1, shadows.Count);
        }

        /// <summary>
        /// Selects what is under the cursor at <paramref name="p"/>, as the modelling page does
        /// </summary>
        private static GeoObjectList Click(Model model, GeoPoint p, GeoVector direction, GeoVector up, out Projection.PickArea pickArea)
        {
            Projection projection = MakeProjection(model, direction, up);
            CADability.Substitutes.PointF cursor = projection.ProjectF(p);
            pickArea = projection.GetPickSpace(new CADability.Substitutes.Rectangle((int)cursor.X - 5, (int)cursor.Y - 5, 10, 10));
            return PickDepthFilter.ObjectsUnderCursor(model, pickArea, new HashSet<Layer>(), false, false);
        }

        /// <summary>
        /// The action is started with a selected solid, edge or face: the click which selected it determines the feature
        /// </summary>
        [TestMethod]
        public void SelectedSolid_ClickDeterminesTheFeature()
        {
            Model model = new Model();
            Solid box = Make3D.MakeBox(GeoPoint.Origin, 10 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis);
            Solid other = Make3D.MakeBox(new GeoPoint(20, 0, 0), 10 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis);
            model.Add(box);
            model.Add(other);
            // in the middle of the top face, the other solid is also selected
            GeoObjectList clicked = Click(model, new GeoPoint(4, 6, 10), -GeoVector.ZAxis, GeoVector.YAxis, out Projection.PickArea pickArea);
            SelectedFeature selected = SelectedFeature.Find(new IGeoObject[] { box, other }, clicked, pickArea, model);
            Assert.IsInstanceOfType(selected.Feature!.Measured, typeof(Face));
            Assert.AreSame(box, selected.Feature.Owner);
            Assert.AreEqual(10.0, selected.Feature.TouchingPoint.z, tol);
            Assert.AreEqual(0.0, selected.Feature.TouchingPoint | new GeoPoint(4, 6, 10), 0.2);
            CollectionAssert.AreEqual(new[] { other }, selected.OtherObjects);
            // close to an edge: the edge or the face, depending on what is selected
            clicked = Click(model, new GeoPoint(10, 6, 10), -GeoVector.ZAxis, GeoVector.YAxis, out pickArea);
            IGeoObject edgeCurve = clicked.Cast<IGeoObject>().First(go => go.Owner is Edge);
            foreach (IGeoObject go in new[] { box, edgeCurve })
            {
                selected = SelectedFeature.Find(new[] { go }, clicked, pickArea, model);
                Assert.AreSame(edgeCurve.Owner, selected.Feature!.Measured);
                Assert.AreSame(box, selected.Feature.Owner);
                Assert.AreEqual(0.0, selected.Feature.TouchingPoint | new GeoPoint(10, 6, 10), 0.2);
                Assert.AreEqual(0, selected.OtherObjects.Length);
            }
            Face face = clicked.OfType<Face>().First();
            Assert.AreSame(face, SelectedFeature.Find(new[] { face }, clicked, pickArea, model).Feature!.Measured);
        }

        [TestMethod]
        public void SelectedPath_ClickedSegmentIsTheFeature()
        {
            Path path = Path.Construct();
            path.Set(new ICurve[] { Line.TwoPoints(GeoPoint.Origin, new GeoPoint(10, 0, 0)), Line.TwoPoints(new GeoPoint(10, 0, 0), new GeoPoint(10, 10, 0)) });
            Model model = new Model();
            model.Add(path);
            GeoObjectList clicked = Click(model, new GeoPoint(10, 5, 0), -GeoVector.ZAxis, GeoVector.YAxis, out Projection.PickArea pickArea);
            Feature feature = SelectedFeature.Find(new[] { path }, clicked, pickArea, model).Feature;
            Assert.IsNotNull(feature);
            Assert.AreSame(path, feature.Owner);
            AssertPoint(new GeoPoint(10, 0, 0), ((Line)feature.Measured).StartPoint);
            Assert.AreEqual(5.0, feature.TouchingPoint.y, 0.2);
        }

        /// <summary>
        /// The front and the back side of the circle have the same position on the screen
        /// </summary>
        [TestMethod]
        public void SelectedCircle_FrontIsTouched()
        {
            Model model = new Model();
            Ellipse circle = Circle(GeoPoint.Origin, GeoVector.ZAxis, 8);
            model.Add(circle);
            GeoObjectList clicked = Click(model, new GeoPoint(3, 0, 0), GeoVector.YAxis, GeoVector.ZAxis, out Projection.PickArea pickArea);
            Feature feature = SelectedFeature.Find(new[] { circle }, clicked, pickArea, model).Feature;
            Assert.IsNotNull(feature);
            Assert.AreEqual(-Math.Sqrt(64 - 9), feature.TouchingPoint.y, 0.1);
        }

        /// <summary>
        /// Selected by a rectangle: only unambiguous objects can be used as the first feature, the others are moved together with the clicked one
        /// </summary>
        [TestMethod]
        public void SelectedWithoutClick()
        {
            Model model = new Model();
            Solid cylinder = Cylinder(0, 0, 1);
            Line line = Line.TwoPoints(new GeoPoint(5, 0, 0), new GeoPoint(5, 10, 0));
            model.Add(cylinder);
            model.Add(line);
            IGeoObject[] none = new IGeoObject[0];
            SelectedFeature selected = SelectedFeature.Find(new[] { cylinder }, none, null, model);
            Assert.IsNull(selected.Feature);
            CollectionAssert.AreEqual(new[] { cylinder }, selected.OtherObjects);
            selected = SelectedFeature.Find(new[] { line }, none, null, model);
            Assert.AreSame(line, selected.Feature!.Measured);
            Assert.AreEqual(0, selected.OtherObjects.Length);
            selected = SelectedFeature.Find(none, none, null, model); // nothing is selected
            Assert.IsNull(selected.Feature);
            Assert.AreEqual(0, selected.OtherObjects.Length);
        }

        private static Projection MakeProjection(Model model, GeoVector direction, GeoVector up)
        {
            Projection projection = new Projection(direction, up);
            projection.SetPlacement(new CADability.Substitutes.Rectangle(0, 0, 1000, 1000), new BoundingRect(-50, -50, 50, 50));
            // the view sets the model extent to the projection, which determines the depth range of the pick area
            typeof(Projection).GetMethod("SetExtent", BindingFlags.NonPublic | BindingFlags.Instance)!.Invoke(projection, new object[] { model.Extent });
            projection.GetPickSpace(new CADability.Substitutes.Rectangle(0, 0, 1, 1)); // initializes the projection
            return projection;
        }

        /// <summary>
        /// The features found with the cursor at <paramref name="p"/>, 10 pixels are one unit
        /// </summary>
        private static Feature[] Pick(Model model, GeoPoint p, GeoVector direction, GeoVector up)
        {
            Projection projection = MakeProjection(model, direction, up);
            CADability.Substitutes.PointF cursor = projection.ProjectF(p);
            return VisibleFeatures.UnderCursor(model, projection, cursor.X, cursor.Y, 5, new HashSet<Layer>()).ToArray();
        }

        /// <summary>
        /// A plate above different objects, everything seen from above: only the plate can be clicked.
        /// </summary>
        [TestMethod]
        public void HiddenPointsAndEdges_AreNotFound()
        {
            Model model = new Model();
            Solid plate = Make3D.MakeBox(new GeoPoint(-30, -30, 50), 60 * GeoVector.XAxis, 60 * GeoVector.YAxis, 2 * GeoVector.ZAxis);
            Solid box = Make3D.MakeBox(new GeoPoint(5, 5, 0), 10 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis);
            Point point = Point.Construct();
            point.Location = new GeoPoint(-10, -10, 0);
            Line vertical = Line.TwoPoints(new GeoPoint(-10, 10, 0), new GeoPoint(-10, 10, 20)); // parallel to the view direction
            Path path = Path.Construct(); // the first segment is above the plate, but not under the cursor
            path.Set(new ICurve[] { Line.TwoPoints(new GeoPoint(20, -10, 80), new GeoPoint(10, -10, 80)), Line.TwoPoints(new GeoPoint(10, -10, 80), new GeoPoint(10, -10, 0)),
                Line.TwoPoints(new GeoPoint(10, -10, 0), new GeoPoint(0, -10, 0)) });
            foreach (IGeoObject go in new IGeoObject[] { plate, box, point, vertical, path }) model.Add(go);
            foreach (GeoPoint p in new[] { new GeoPoint(5, 5, 0), new GeoPoint(10, 5, 0), new GeoPoint(-10, -10, 0), new GeoPoint(-10, 10, 0), new GeoPoint(5, -10, 0) })
            {
                Feature[] found = Pick(model, p, -GeoVector.ZAxis, GeoVector.YAxis);
                Assert.AreEqual(1, found.Length, $"at {p}");
                Assert.AreSame(plate, found[0].Owner);
                Assert.IsInstanceOfType(found[0].Measured, typeof(Face));
                AssertPoint(new GeoPoint(p.x, p.y, 52), found[0].TouchingPoint);
            }
            // without the plate the same positions hit the objects behind it
            model.Remove(plate);
            Assert.AreEqual(new GeoPoint(5, 5, 10), ((Vertex)Pick(model, new GeoPoint(5, 5, 0), -GeoVector.ZAxis, GeoVector.YAxis)[0].Measured).Position);
            Assert.IsInstanceOfType(Pick(model, new GeoPoint(10, 5, 0), -GeoVector.ZAxis, GeoVector.YAxis)[0].Measured, typeof(Edge));
            Assert.AreSame(point, Pick(model, point.Location, -GeoVector.ZAxis, GeoVector.YAxis)[0].Owner);
        }

        /// <summary>
        /// Both ends of an edge parallel to the view direction are at the same position on the screen
        /// </summary>
        [TestMethod]
        public void EdgeSeenEndOn_FrontVertexIsFound()
        {
            foreach (GeoVector direction in new[] { -GeoVector.ZAxis, GeoVector.ZAxis })
            {
                Model model = new Model();
                model.Add(Make3D.MakeBox(GeoPoint.Origin, 10 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis));
                Feature[] found = Pick(model, new GeoPoint(10, 10, 0), direction, GeoVector.YAxis);
                Vertex[] vertices = found.Select(f => f.Measured).OfType<Vertex>().ToArray();
                Assert.AreEqual(1, vertices.Length);
                AssertPoint(new GeoPoint(10, 10, direction.z < 0 ? 10 : 0), vertices[0].Position);
                Assert.AreSame(vertices[0], found[0].Measured);
            }
        }

        /// <summary>
        /// The circular edges of a cylinder seen from the side: the front of the circle must be found, not the hidden back side
        /// </summary>
        [TestMethod]
        public void CircleSeenFromTheSide_FrontIsFound()
        {
            Model model = new Model();
            model.Add(Cylinder(0, 0, 8));
            Feature circle = Pick(model, new GeoPoint(3, 0, 10), GeoVector.YAxis, GeoVector.ZAxis)[0];
            Assert.IsInstanceOfType(circle.Measured, typeof(Edge));
            Assert.AreEqual(-Math.Sqrt(64 - 9), circle.TouchingPoint.y, 1e-3);
        }
    }
}
