using CADability;
using CADability.Actions;
using CADability.GeoObject;
using CADability.Substitutes;
using System;
using System.Collections.Generic;
using System.Linq;
using Path = CADability.GeoObject.Path;

namespace ShapeIt
{
    /// <summary>
    /// Rounds or chamfers one or more corners of a planar path, see <see cref="ParametricPath.RoundCorners"/> and <see cref="ParametricPath.ChamferCorners"/>.
    /// More corners can be added or removed by clicking close to them.
    /// </summary>
    internal class PathCornerAction : ConstructAction
    {
        // the last values are proposed the next time
        private static double lastRadius = 0.0;
        private static double lastChamfer = 0.0;

        private readonly Path path; // the path in the model, which will be modified
        private readonly ParametricPath parametricPath; // for the original geometry of the path
        private readonly List<int> corners;
        private readonly bool round; // true: rounding, false: chamfer
        private double length; // the radius or the length of the chamfer at the curve before the corner
        private double secondLength; // the length of the chamfer at the curve behind the corner
        private bool secondIsFixed; // the second length has been specified by the user
        private Path? result; // the modified path or null, if there is no valid result
        private readonly Feedback feedback;

        /// <param name="path">The path in the model</param>
        /// <param name="parametricPath">Created from this path, the indices refer to this object</param>
        /// <param name="corners">The corners to modify</param>
        /// <param name="round">true: insert arcs, false: insert lines</param>
        public PathCornerAction(Path path, ParametricPath parametricPath, int[] corners, bool round)
        {
            this.path = path;
            this.parametricPath = parametricPath;
            this.corners = new List<int>(corners);
            this.round = round;
            length = round ? lastRadius : lastChamfer;
            if (Calculate() == null)
            {   // no previous value or not possible here
                length = corners.SelectMany(i => new[] { i, (i + 1) % parametricPath.Count }).Min(i => parametricPath.Path.Curve(i).Length) / 5;
                length = Math.Max(Math.Round(length, 1), 0.1);
            }
            secondLength = length;
            // a thin line in the transparent shadow color would hardly be visible
            feedback = new Feedback { CreatedObjectsColor = Color.Blue, CreatedObjectsAlpha = 255 };
        }

        public override string GetID()
        {
            return round ? "Constr.Path.Round" : "Constr.Path.Chamfer";
        }

        public override void OnSetAction()
        {
            base.TitleId = GetID();
            List<InputObject> actionInputs = new List<InputObject>();

            LengthInput lengthInput = new LengthInput(round ? "Path.Radius" : "Path.Chamfer.Length");
            LengthInput? secondInput = null;
            lengthInput.GetLengthEvent += () => length;
            lengthInput.SetLengthEvent += (double l) =>
            {
                length = l;
                if (!secondIsFixed)
                {
                    secondLength = l;
                    secondInput?.ForceValue(l);
                }
                return Refresh();
            };
            actionInputs.Add(lengthInput);

            if (!round)
            {
                secondInput = new LengthInput("Path.Chamfer.SecondLength");
                secondInput.Optional = true;
                secondInput.GetLengthEvent += () => secondLength;
                secondInput.SetLengthEvent += (double l) =>
                {
                    secondIsFixed = true;
                    secondLength = l;
                    return Refresh();
                };
                actionInputs.Add(secondInput);
            }

            GeoObjectInput cornersInput = new GeoObjectInput("Path.MoreCorners");
            cornersInput.MultipleInput = true;
            cornersInput.Optional = true;
            cornersInput.MouseOverGeoObjectsEvent += OnMouseOverCorner;
            actionInputs.Add(cornersInput);

            SetInput(actionInputs.ToArray());
            base.OnSetAction();
            feedback.Attach(CurrentMouseView);
            Refresh();
        }

        private bool OnMouseOverCorner(GeoObjectInput sender, IGeoObject[] geoObjects, bool up)
        {
            if (!geoObjects.Contains(path)) return false;
            int pickRadius = Frame.GetIntSetting("Select.PickRadius", 5);
            Projection.PickArea pickArea = CurrentMouseView.Projection.GetPickSpace(new Rectangle(sender.currentMousePoint.X - pickRadius,
                sender.currentMousePoint.Y - pickRadius, 2 * pickRadius, 2 * pickRadius));
            int index = PathFeedback.CurveUnderCursor(parametricPath, pickArea, out GeoPoint point);
            int corner = index < 0 ? -1 : parametricPath.GetClosestCorner(index, point);
            if (corner < 0) return false;
            if (up)
            {
                if (!corners.Remove(corner)) corners.Add(corner);
                Refresh();
            }
            return true;
        }

        private Path? Calculate()
        {
            if (corners.Count == 0) return null;
            return round ? parametricPath.RoundCorners(corners, length) : parametricPath.ChamferCorners(corners, length, secondIsFixed ? secondLength : length);
        }

        private bool Refresh()
        {
            result = Calculate();
            feedback.Clear();
            if (result != null) feedback.CreatedObjects.Add(result);
            feedback.FrontFaces.AddRange(PathFeedback.CornerMarks(parametricPath, corners, CurrentMouseView));
            ParametricPath? modified = result == null || !round ? null : ParametricPath.Create(result);
            if (modified != null)
            {
                int arc = PathFeedback.ClosestCurve(modified, parametricPath.GetCornerPoint(corners[0]));
                if (modified.Path.Curve(arc) is Ellipse) feedback.Arrows.AddRange(PathFeedback.RadiusArrow(modified, arc, CurrentMouseView));
            }
            feedback.Refresh();
            return result != null;
        }

        public override void OnViewsChanged()
        {
            feedback.Detach();
            feedback.Attach(CurrentMouseView);
            base.OnViewsChanged();
        }
        public override void OnDisplayChanged(DisplayChangeArg d)
        {
            Refresh(); // the size of the marks and arrows should change
            base.OnDisplayChanged(d);
        }
        public override void OnDone()
        {
            if (result != null)
            {
                if (round) lastRadius = length;
                else lastChamfer = length;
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
