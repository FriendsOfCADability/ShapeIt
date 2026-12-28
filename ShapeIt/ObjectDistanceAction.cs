using CADability;
using CADability.Actions;
using CADability.Attribute;
using CADability.GeoObject;
using CADability.Substitutes;
using System;
using System.Collections.Generic;
using System.Linq;
using Point = CADability.GeoObject.Point;

namespace ShapeIt
{
    /// <summary>
    /// Changes the distance of two objects. The user clicks a feature (a point, curve, edge, axis or face) of each object. The
    /// perpendicular connection between the two features (see <see cref="DistanceCalculator"/>) is displayed as a dimension and its
    /// length may be changed. Then one of the objects or both objects are moved as a whole along this connection. Where the
    /// connection is ambiguous, e.g. for cylindrical faces, the clicked positions determine the side.
    /// </summary>
    public class ObjectDistanceAction : ConstructAction
    {
        /// <summary>Which object is moved, corresponds to the values in the string resource "ObjectDistance.Mode.Values"</summary>
        public enum Mode { Forward, Symmetric, Backward }

        /// <summary>
        /// The clicked part of an object
        /// </summary>
        public sealed class Feature
        {
            /// <summary>The object from which the distance is measured: a <see cref="Vertex"/>, <see cref="Edge"/>, <see cref="ICurve"/> or <see cref="Face"/></summary>
            public readonly object Measured;
            /// <summary>The object in the model, which is moved</summary>
            public readonly IGeoObject Owner;
            /// <summary>Where the feature was clicked</summary>
            public readonly GeoPoint TouchingPoint;

            public Feature(object measured, IGeoObject owner, GeoPoint touchingPoint)
            {
                Measured = measured;
                Owner = owner;
                TouchingPoint = touchingPoint;
            }

            /// <summary>The shell to which a face, edge or vertex belongs, otherwise null</summary>
            public Shell? Shell
            {
                get
                {
                    Edge? edge = Measured as Edge ?? (Measured as Vertex)?.Edges?.FirstOrDefault();
                    return (Measured as Face ?? edge?.PrimaryFace)?.Owner as Shell;
                }
            }
        }

        private Feature? first; // the distance is measured from this feature
        private Feature? second; // to this feature
        private DistanceResult measured = DistanceResult.Invalid; // the connection from first to second before the movement
        private double distance; // the new distance
        private Mode mode = Mode.Forward;
        private readonly Feedback feedback = new Feedback();
        private readonly Dictionary<IGeoObject, IGeoObject> clones = new Dictionary<IGeoObject, IGeoObject>(); // unmoved copies for the preview

        private LengthInput distanceInput = null!;

        public override string GetID()
        {
            return "Constr.ObjectDistance";
        }

        public override void OnSetAction()
        {
            base.TitleId = "Constr.ObjectDistance";

            BRepObjectInput firstInput = new BRepObjectInput("ObjectDistance.First");
            firstInput.FreeObjects = true;
            firstInput.MouseOverBRepObjectsEvent += OnMouseOverFirst;

            BRepObjectInput secondInput = new BRepObjectInput("ObjectDistance.Second");
            secondInput.FreeObjects = true;
            secondInput.ForwardMouseInputTo = firstInput;
            secondInput.MouseOverBRepObjectsEvent += OnMouseOverSecond;

            distanceInput = new LengthInput("ObjectDistance.Distance");
            distanceInput.GetLengthEvent += () => distance;
            distanceInput.SetLengthEvent += (double length) => { distance = length; Refresh(); return true; };
            distanceInput.ForwardMouseInputTo = new object[] { firstInput, secondInput };

            MultipleChoiceInput modeInput = new MultipleChoiceInput("ObjectDistance.Mode", "ObjectDistance.Mode.Values", (int)mode);
            modeInput.Optional = true;
            modeInput.SetChoiceEvent += (int val) => { mode = (Mode)val; Refresh(); };

            SetInput(firstInput, secondInput, distanceInput, modeInput);
            base.OnSetAction();
            feedback.Attach(CurrentMouseView);
        }

        private bool OnMouseOverFirst(BRepObjectInput sender, object[] bRepObjects, bool up)
        {
            Feature? found = Candidates(sender).FirstOrDefault(f => second == null || Measure(f, second).IsValid);
            if (up && found != null)
            {
                first = found;
                sender.SetBRepObject(new object[] { found.Measured }, found.Measured);
                SetMeasured();
            }
            return found != null;
        }

        private bool OnMouseOverSecond(BRepObjectInput sender, object[] bRepObjects, bool up)
        {
            if (first == null) return false;
            Feature? found = Candidates(sender).FirstOrDefault(f => Measure(first, f).IsValid);
            second = found; // also as a preview, while the mouse is moving
            if (up && found != null) sender.SetBRepObject(new object[] { found.Measured }, found.Measured);
            SetMeasured();
            return found != null;
        }

        /// <summary>
        /// The connection between the two features. Invalid, if there is no perpendicular connection, if the direction is undefined or if the
        /// features belong to the same object, because then the distance cannot be changed by moving the object.
        /// </summary>
        public static DistanceResult Measure(Feature first, Feature second)
        {
            if (first.Owner == second.Owner) return DistanceResult.Invalid;
            DistanceResult res = DistanceCalculator.CalculateTouched(first.Measured, first.TouchingPoint, second.Measured, second.TouchingPoint);
            return res.IsValid && res.Direction.IsValid() ? res : DistanceResult.Invalid;
        }

        /// <summary>
        /// The movement of the first and the second object, which changes the length of the connection to <paramref name="distance"/>
        /// </summary>
        public static (GeoVector first, GeoVector second) Offsets(DistanceResult measured, double distance, Mode mode)
        {
            if (!measured.IsValid) return (GeoVector.NullVector, GeoVector.NullVector);
            GeoVector offset = (distance - measured.Length) * measured.Direction;
            switch (mode)
            {
                case Mode.Forward: return (GeoVector.NullVector, offset);
                case Mode.Backward: return (-offset, GeoVector.NullVector);
                default: return (-0.5 * offset, 0.5 * offset);
            }
        }

        private void SetMeasured()
        {
            measured = first != null && second != null ? Measure(first, second) : DistanceResult.Invalid;
            if (measured.IsValid) distanceInput.ForceValue(measured.Length); // calls Refresh
            else Refresh();
        }

        /// <summary>
        /// The object in the model to which a vertex, edge, axis, curve, point or face belongs
        /// </summary>
        /// <param name="bRepObject">The part of the object</param>
        /// <param name="facesUnderCursor">Used for edges, which don't know the face to which they belong</param>
        public static IGeoObject? ModelObject(object bRepObject, IEnumerable<Face> facesUnderCursor)
        {
            switch (bRepObject)
            {
                case Vertex vertex:
                    return vertex.Edges.Select(e => ModelObject(e, facesUnderCursor)).FirstOrDefault(o => o != null);
                case Edge edge:
                    return new[] { edge.PrimaryFace, edge.SecondaryFace }.Concat(facesUnderCursor.Where(f => f.AllEdges.Contains(edge)))
                        .Where(f => f != null).Select(f => ModelObject(f, facesUnderCursor)).FirstOrDefault(o => o != null);
                case IGeoObject geoObject:
                    if (geoObject.UserData.GetData("CADability.AxisOf") is Face[] axisOf && axisOf.Length > 0) return ModelObject(axisOf[0], facesUnderCursor);
                    while (geoObject.Owner is IGeoObject owner) geoObject = owner;
                    return geoObject.Owner is Model ? geoObject : null;
            }
            return null;
        }

        /// <summary>
        /// The visible features under the cursor, the most specific first: points, axes, edges and curves, faces. The objects found by the
        /// input itself are not used, because some of them may be hidden behind a face.
        /// </summary>
        private IEnumerable<Feature> Candidates(BRepObjectInput sender)
        {
            IView view = CurrentMouseView;
            HashSet<Layer> visibleLayers = view is ModelView modelView ? new HashSet<Layer>(modelView.GetVisibleLayers()) : new HashSet<Layer>();
            return VisibleFeatures.UnderCursor(view.Model, view.Projection, sender.currentMousePoint.X, sender.currentMousePoint.Y,
                Frame.GetIntSetting("Select.PickRadius", 5), visibleLayers);
        }

        private void Refresh()
        {
            feedback.Clear();
            (GeoVector firstOffset, GeoVector secondOffset) = Offsets(measured, distance, mode);
            if (first != null) ShowFeature(first, firstOffset, feedback.BackFaces);
            if (second != null) ShowFeature(second, secondOffset, feedback.FrontFaces);
            if (first != null && second != null && measured.IsValid)
            {
                FeedbackArrow.ArrowFlags flags = mode == Mode.Forward ? FeedbackArrow.ArrowFlags.secondRed
                    : mode == Mode.Backward ? FeedbackArrow.ArrowFlags.firstRed : FeedbackArrow.ArrowFlags.firstRed | FeedbackArrow.ArrowFlags.secondRed;
                feedback.Arrows.AddRange(Dimension(first, second, measured.StartPoint + firstOffset, measured.EndPoint + secondOffset, flags));
            }
            feedback.Refresh();
        }

        /// <summary>
        /// Highlights the feature and shows a copy of its object, both at the new position
        /// </summary>
        private void ShowFeature(Feature feature, GeoVector offset, GeoObjectList highlighted)
        {
            IGeoObject? display = Helper.ToGeoObject(feature.Measured);
            bool moved = offset.Length > Precision.eps;
            ModOp move = ModOp.Translate(offset);
            if (display != null)
            {
                display = display is Face ? display : Helper.ThickLines(display);
                if (moved)
                {
                    display = display.Clone();
                    display.Modify(move);
                }
                highlighted.Add(display);
            }
            if (moved)
            {
                if (!clones.TryGetValue(feature.Owner, out IGeoObject? original)) clones[feature.Owner] = original = feature.Owner.Clone();
                AddMovedObject(original, move, highlighted, feedback.ShadowFaces);
            }
        }

        /// <summary>
        /// Adds a moved copy of the whole object to one of the two lists: objects with faces are displayed as a transparent shadow. This is hardly
        /// visible for the thin lines of a path or another curve, so they are displayed in the color of the clicked feature. The feature itself
        /// can still be distinguished, because it has thick lines.
        /// </summary>
        public static void AddMovedObject(IGeoObject original, ModOp move, GeoObjectList highlighted, GeoObjectList shadows)
        {
            IGeoObject copy = original.Clone();
            copy.Modify(move);
            (HasOnlyCurves(copy) ? highlighted : shadows).Add(copy);
        }

        private static bool HasOnlyCurves(IGeoObject geoObject)
        {
            if (geoObject is ICurve || geoObject is Point) return true;
            if (!(geoObject is Block) || geoObject.NumChildren == 0) return false;
            return Enumerable.Range(0, geoObject.NumChildren).All(i => HasOnlyCurves(geoObject.Child(i)));
        }

        private GeoObjectList Dimension(Feature from, Feature to, GeoPoint startPoint, GeoPoint endPoint, FeedbackArrow.ArrowFlags flags)
        {
            // the dimension should not be covered by the object which stays in place
            Shell? shell = mode == Mode.Backward ? to.Shell ?? from.Shell : from.Shell ?? to.Shell;
            if (shell != null)
            {
                return FeedbackArrow.MakeLengthArrow(shell, startPoint, endPoint, null, measured.Direction, GeoPoint.Invalid, CurrentMouseView, flags);
            }
            if ((startPoint | endPoint) < Precision.eps) return new GeoObjectList(); // there is no direction for the dimension line
            GeoVector side = CurrentMouseView.Projection.Direction.Normalized ^ measured.Direction;
            if (side.Length < 1e-3) side = CurrentMouseView.Projection.ProjectionPlane.DirectionX; // the connection points to the viewer
            side.Norm();
            BoundingBox extent = from.Owner.GetBoundingCube();
            extent.MinMax(to.Owner.GetBoundingCube());
            if ((extent.GetCenter() - startPoint) * side > 0) side = -side;
            return FeedbackArrow.MakePlanarLengthArrow(startPoint, endPoint, measured.Direction, side, startPoint, CurrentMouseView, flags);
        }

        public override void OnViewsChanged()
        {
            feedback.Detach();
            feedback.Attach(CurrentMouseView);
            base.OnViewsChanged();
        }

        public override void OnDisplayChanged(DisplayChangeArg d)
        {
            Refresh(); // the position and size of the arrows should change
            base.OnDisplayChanged(d);
        }

        public override void OnDone()
        {
            if (first != null && second != null && measured.IsValid) Apply(first, second, Offsets(measured, distance, mode), Frame.Project);
            base.OnDone();
        }

        /// <summary>
        /// Moves the objects as a single undo step
        /// </summary>
        public static void Apply(Feature first, Feature second, (GeoVector first, GeoVector second) offsets, Project project)
        {
            if (offsets.first.Length <= Precision.eps && offsets.second.Length <= Precision.eps) return;
            using (project.Undo.UndoFrame)
            {
                if (offsets.first.Length > Precision.eps) first.Owner.Modify(ModOp.Translate(offsets.first));
                if (offsets.second.Length > Precision.eps) second.Owner.Modify(ModOp.Translate(offsets.second));
            }
        }

        public override void OnRemoveAction()
        {
            feedback.Detach();
            base.OnRemoveAction();
        }
    }
}
