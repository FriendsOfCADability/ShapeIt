using CADability;
using CADability.Actions;
using CADability.GeoObject;
using CADability.Substitutes;
using System;
using System.Collections.Generic;
using System.Linq;
using ArcDistance = CADability.ParametricPath.ArcDistance;
using DistanceMode = CADability.ParametricPath.DistanceMode;
using Path = CADability.GeoObject.Path;

namespace ShapeIt
{
    /// <summary>
    /// Modifies the distance of two parallel lines or two arcs in a planar path, see <see cref="ParametricPath.ModifyDistance"/>.
    /// The first curve may be selected in this action.
    /// </summary>
    internal class PathDistanceAction : ConstructAction
    {
        private readonly Path path; // the path in the model, which will be modified
        private readonly ParametricPath parametricPath; // for the original geometry of the path
        private int first; // the distance is measured from this curve, -1: must be selected by the user
        private readonly int second; // to this curve, which is usually the curve which was clicked
        private ArcDistance arcDistance;
        private DistanceMode mode;
        private readonly GeoPoint touchingPoint;
        private readonly HashSet<int> moreForward = new HashSet<int>(); // moved together with second
        private readonly HashSet<int> moreBackward = new HashSet<int>(); // moved together with first
        private readonly bool selectFirst;
        private double distance;
        private Path? result; // the modified path or null, if there is no valid result
        private readonly Feedback feedback;

        private LengthInput distanceInput = null!;

        /// <param name="path">The path in the model</param>
        /// <param name="parametricPath">Created from this path, the indices refer to this object</param>
        /// <param name="first">Index of the first curve or -1, if this curve has to be selected by the user</param>
        /// <param name="second">Index of the second curve</param>
        /// <param name="arcDistance">How to measure the distance of arcs</param>
        /// <param name="mode">Which curve should move</param>
        /// <param name="touchingPoint">Where the path was clicked</param>
        public PathDistanceAction(Path path, ParametricPath parametricPath, int first, int second, ArcDistance arcDistance, DistanceMode mode, GeoPoint touchingPoint)
        {
            this.path = path;
            this.parametricPath = parametricPath;
            this.first = first;
            this.second = second;
            this.arcDistance = arcDistance;
            this.mode = mode;
            this.touchingPoint = touchingPoint;
            selectFirst = first < 0;
            distance = selectFirst ? 0.0 : parametricPath.GetDistance(first, second, arcDistance);
            // a thin line in the transparent shadow color would hardly be visible
            feedback = new Feedback { CreatedObjectsColor = Color.Blue, CreatedObjectsAlpha = 255 };
        }

        public override string GetID()
        {
            return "Constr.Path.Distance";
        }

        public override void OnSetAction()
        {
            base.TitleId = "Constr.Path.Distance";
            List<InputObject> actionInputs = new List<InputObject>();

            if (selectFirst)
            {
                GeoObjectInput toCurveInput = new GeoObjectInput("Path.Distance.ToCurve");
                toCurveInput.MouseOverGeoObjectsEvent += OnMouseOverFirst;
                actionInputs.Add(toCurveInput);
            }

            distanceInput = new LengthInput("DistanceTo.Distance");
            distanceInput.GetLengthEvent += () => distance;
            distanceInput.SetLengthEvent += (double length) => { distance = length; return Refresh(); };
            actionInputs.Add(distanceInput);

            if (parametricPath.Path.Curve(second) is Ellipse)
            {
                MultipleChoiceInput arcDistanceInput = new MultipleChoiceInput("Path.ArcDistance", "Path.ArcDistance.Values", (int)arcDistance);
                arcDistanceInput.Optional = true;
                arcDistanceInput.SetChoiceEvent += OnSetArcDistance;
                actionInputs.Add(arcDistanceInput);
            }

            actionInputs.Add(MoreCurvesInput("DistanceTo.MoreForwardObjects", moreForward, moreBackward));
            actionInputs.Add(MoreCurvesInput("DistanceTo.MoreBackwardObjects", moreBackward, moreForward));

            // the values forward, symmetric and backward correspond to the values of DistanceMode
            MultipleChoiceInput modeInput = new MultipleChoiceInput("DistanceTo.Mode", "DistanceTo.Mode.Values", (int)mode);
            modeInput.Optional = true;
            modeInput.SetChoiceEvent += (int val) => { mode = (DistanceMode)val; Refresh(); };
            actionInputs.Add(modeInput);

            SetInput(actionInputs.ToArray());
            base.OnSetAction();
            feedback.Attach(CurrentMouseView);
            ShowFeedback(parametricPath);
        }

        private GeoObjectInput MoreCurvesInput(string resourceId, HashSet<int> curves, HashSet<int> otherSide)
        {
            GeoObjectInput res = new GeoObjectInput(resourceId);
            res.MultipleInput = true;
            res.Optional = true;
            res.MouseOverGeoObjectsEvent += (GeoObjectInput sender, IGeoObject[] geoObjects, bool up) =>
            {
                int index = CurveUnderCursor(sender, geoObjects, out _);
                if (index < 0 || index == first || index == second) return false;
                if (up)
                {
                    if (!curves.Remove(index))
                    {
                        curves.Add(index);
                        otherSide.Remove(index);
                    }
                    sender.SetGeoObject(curves.Select(i => (IGeoObject)parametricPath.Path.Curve(i)).ToArray(), null!);
                    Refresh();
                }
                return true;
            };
            return res;
        }

        private int CurveUnderCursor(GeoObjectInput sender, IGeoObject[] geoObjects, out GeoPoint point)
        {
            point = GeoPoint.Invalid;
            if (!geoObjects.Contains(path)) return -1;
            int pickRadius = Frame.GetIntSetting("Select.PickRadius", 5);
            Projection.PickArea pickArea = CurrentMouseView.Projection.GetPickSpace(new Rectangle(sender.currentMousePoint.X - pickRadius,
                sender.currentMousePoint.Y - pickRadius, 2 * pickRadius, 2 * pickRadius));
            return PathFeedback.CurveUnderCursor(parametricPath, pickArea, out point);
        }

        private bool OnMouseOverFirst(GeoObjectInput sender, IGeoObject[] geoObjects, bool up)
        {
            int index = CurveUnderCursor(sender, geoObjects, out _);
            if (index >= 0 && double.IsNaN(parametricPath.GetDistance(index, second, arcDistance)))
            {   // the outermost points of the arcs may not exist
                if (arcDistance == ArcDistance.Centers || double.IsNaN(parametricPath.GetDistance(index, second))) index = -1;
                else if (up) arcDistance = ArcDistance.Centers;
            }
            first = index; // also as a preview, while the mouse is moving
            result = null;
            if (up && index >= 0)
            {
                distance = parametricPath.GetDistance(first, second, arcDistance);
                distanceInput.ForceValue(distance);
                sender.SetGeoObject(new IGeoObject[] { (IGeoObject)parametricPath.Path.Curve(first) }, null!);
            }
            ShowFeedback(parametricPath);
            return index >= 0;
        }

        private void OnSetArcDistance(int val)
        {
            arcDistance = (ArcDistance)val;
            if (first >= 0)
            {   // show the current value for this kind of distance
                double current = parametricPath.GetDistance(first, second, arcDistance);
                if (!double.IsNaN(current))
                {
                    distance = current;
                    distanceInput.ForceValue(distance);
                }
            }
            Refresh();
        }

        private bool Refresh()
        {
            result = null;
            if (first >= 0) result = parametricPath.ModifyDistance(first, second, distance, mode, arcDistance, moreBackward, moreForward);
            ParametricPath? modified = result == null ? null : ParametricPath.Create(result);
            ShowFeedback(modified ?? parametricPath);
            return result != null;
        }

        private void ShowFeedback(ParametricPath toShow)
        {
            feedback.Clear();
            if (result != null) feedback.CreatedObjects.Add(result);
            feedback.FrontFaces.AddRange(PathFeedback.Curves(toShow, moreForward.Append(second)));
            if (first >= 0)
            {
                feedback.BackFaces.AddRange(PathFeedback.Curves(toShow, moreBackward.Append(first)));
                FeedbackArrow.ArrowFlags flags = mode == DistanceMode.MoveSecond ? FeedbackArrow.ArrowFlags.secondRed
                    : mode == DistanceMode.MoveFirst ? FeedbackArrow.ArrowFlags.firstRed : FeedbackArrow.ArrowFlags.firstRed | FeedbackArrow.ArrowFlags.secondRed;
                feedback.Arrows.AddRange(PathFeedback.DistanceArrow(toShow, first, second, arcDistance, touchingPoint, CurrentMouseView, flags));
            }
            feedback.Refresh();
        }

        public override void OnViewsChanged()
        {
            feedback.Detach();
            feedback.Attach(CurrentMouseView);
            base.OnViewsChanged();
        }
        public override void OnDisplayChanged(DisplayChangeArg d)
        {
            // the position and size of the arrows should change
            if (result != null) Refresh();
            else ShowFeedback(parametricPath);
            base.OnDisplayChanged(d);
        }
        public override void OnDone()
        {
            if (result != null)
            {
                using (Frame.Project.Undo.UndoFrame)
                {
                    path.CopyGeometry(result);
                }
            }
            base.OnDone();
        }
        public override void OnRemoveAction()
        {
            feedback.Detach();
            base.OnRemoveAction();
        }
    }
}
