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
    /// Modifies the radius of one or more arcs in a planar path, see <see cref="ParametricPath.ModifyRadius"/>
    /// </summary>
    internal class PathRadiusAction : ConstructAction
    {
        private readonly Path path; // the path in the model, which will be modified
        private readonly ParametricPath parametricPath; // for the original geometry of the path
        private readonly int[] arcs; // all these arcs get the new radius
        private readonly int[] coupledArcs; // the opposite arcs in a band, which are also modified
        private readonly int touchedArc; // the radius is displayed at this arc
        private readonly bool keepCenter;
        private double radius;
        private Path? result; // the modified path or null, if there is no valid result
        private readonly Feedback feedback;

        /// <param name="path">The path in the model</param>
        /// <param name="parametricPath">Created from this path, the indices refer to this object</param>
        /// <param name="arcs">Indices of the arcs to modify</param>
        /// <param name="touchedArc">One of these arcs, where the radius is displayed</param>
        /// <param name="keepCenter">true: the center is fixed, false: the connected curves are fixed</param>
        public PathRadiusAction(Path path, ParametricPath parametricPath, int[] arcs, int touchedArc, bool keepCenter)
        {
            this.path = path;
            this.parametricPath = parametricPath;
            this.arcs = arcs;
            coupledArcs = parametricPath.GetCoupledArcs(arcs);
            this.touchedArc = touchedArc;
            this.keepCenter = keepCenter;
            radius = ((Ellipse)parametricPath.Path.Curve(touchedArc)).MajorRadius;
            // a thin line in the transparent shadow color would hardly be visible
            feedback = new Feedback { CreatedObjectsColor = Color.Blue, CreatedObjectsAlpha = 255 };
        }

        public override string GetID()
        {
            return "Constr.Path.Radius";
        }

        public override void OnSetAction()
        {
            base.TitleId = "Constr.Path.Radius";
            LengthInput radiusInput = new LengthInput("Path.Radius");
            radiusInput.GetLengthEvent += () => radius;
            radiusInput.SetLengthEvent += (double length) => { radius = length; return Refresh(); };
            SetInput(radiusInput);
            base.OnSetAction();
            feedback.Attach(CurrentMouseView);
            ShowFeedback(parametricPath);
        }

        private bool Refresh()
        {
            result = parametricPath.ModifyRadius(arcs, radius, keepCenter);
            ParametricPath? modified = result == null ? null : ParametricPath.Create(result);
            ShowFeedback(modified ?? parametricPath);
            return result != null;
        }

        private void ShowFeedback(ParametricPath toShow)
        {
            feedback.Clear();
            if (result != null) feedback.CreatedObjects.Add(result);
            feedback.FrontFaces.AddRange(PathFeedback.Curves(toShow, arcs));
            feedback.BackFaces.AddRange(PathFeedback.Curves(toShow, coupledArcs));
            feedback.Arrows.AddRange(PathFeedback.RadiusArrow(toShow, touchedArc, CurrentMouseView));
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
