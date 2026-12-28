using CADability;
using CADability.Actions;
using CADability.GeoObject;
using CADability.Substitutes;
using System;
using System.Collections.Generic;
using DistanceMode = CADability.ParametricPath.DistanceMode;
using Path = CADability.GeoObject.Path;

namespace ShapeIt
{
    /// <summary>
    /// Modifies a band in a path: either its width (only in planar paths), see <see cref="ParametricPath.ModifyBandWidth"/>, or its length or the angle of a bend at the
    /// selected position, see <see cref="ParametricPath.ModifyTelescope"/>. Also modifies the angle between two lines, see <see cref="ParametricPath.ModifyLineAngle"/>.
    /// </summary>
    internal class PathBandAction : ConstructAction
    {
        private readonly PathTarget target; // the path or polyline in the model, which will be modified
        private readonly ParametricPath parametricPath; // for the original geometry of the path
        private readonly bool isAngle;
        private readonly string titleId;
        private readonly bool hasMode; // the user can specify, which side moves
        private readonly Func<double, DistanceMode, Path?> modify;
        private readonly Action<Feedback, ParametricPath, DistanceMode, IView> addFeedback;
        private double value; // length or angle in radians
        private DistanceMode mode;
        private Path? result; // the modified path or null, if there is no valid result
        private readonly Feedback feedback;

        private PathBandAction(PathTarget target, ParametricPath parametricPath, double value, bool isAngle, DistanceMode mode,
            Func<double, DistanceMode, Path?> modify, Action<Feedback, ParametricPath, DistanceMode, IView> addFeedback, string titleId = "Constr.Path.Band", bool hasMode = true)
        {
            this.titleId = titleId;
            this.hasMode = hasMode;
            this.target = target;
            this.parametricPath = parametricPath;
            this.value = value;
            this.isAngle = isAngle;
            this.mode = mode;
            this.modify = modify;
            this.addFeedback = addFeedback;
            // a thin line in the transparent shadow color would hardly be visible
            feedback = new Feedback { CreatedObjectsColor = Color.Blue, CreatedObjectsAlpha = 255 };
        }

        /// <summary>Modifies the width of the band, the center line is preserved by default</summary>
        /// <param name="target">The path or polyline in the model</param>
        /// <param name="parametricPath">Created from this object</param>
        /// <param name="band">The band in <paramref name="parametricPath"/></param>
        public static PathBandAction Width(PathTarget target, ParametricPath parametricPath, ParametricPath.Band band)
        {
            return new PathBandAction(target, parametricPath, band.Width, false, DistanceMode.Symmetric,
                (width, mode) => parametricPath.ModifyBandWidth(band, width, mode),
                (feedback, toShow, mode, vw) => PathFeedback.AddBand(feedback, toShow, band, mode, vw));
        }

        /// <summary>Extends the path like a telescope or modifies the angle of a bend</summary>
        /// <param name="target">The path or polyline in the model</param>
        /// <param name="parametricPath">Created from this object</param>
        /// <param name="telescope">The position in <paramref name="parametricPath"/></param>
        public static PathBandAction Telescope(PathTarget target, ParametricPath parametricPath, ParametricPath.Telescope telescope)
        {
            return new PathBandAction(target, parametricPath, telescope.Value, telescope.IsBend, DistanceMode.MoveSecond,
                (value, mode) => parametricPath.ModifyTelescope(telescope, value, mode),
                (feedback, toShow, mode, vw) => PathFeedback.AddTelescope(feedback, toShow, telescope, mode, vw));
        }

        /// <summary>Rotates a line around the corner or the center of the rounding, which connects it with the adjacent line</summary>
        /// <param name="target">The path or polyline in the model</param>
        /// <param name="parametricPath">Created from this object</param>
        /// <param name="angle">The angle in <paramref name="parametricPath"/></param>
        public static PathBandAction LineAngle(PathTarget target, ParametricPath parametricPath, ParametricPath.LineAngle angle)
        {
            return new PathBandAction(target, parametricPath, angle.Value, true, DistanceMode.MoveSecond,
                (value, mode) => parametricPath.ModifyLineAngle(angle, value),
                (feedback, toShow, mode, vw) => PathFeedback.AddLineAngle(feedback, toShow, angle, vw), "Constr.Path.LineAngle", false);
        }

        public override string GetID()
        {
            return titleId;
        }

        public override void OnSetAction()
        {
            base.TitleId = titleId;
            InputObject valueInput;
            if (isAngle)
            {
                AngleInput angleInput = new AngleInput(hasMode ? "Path.Band.Angle" : "Path.LineAngle");
                angleInput.GetAngleEvent += () => new Angle(value);
                angleInput.SetAngleEvent += (Angle angle) => { value = angle; return Refresh(); };
                valueInput = angleInput;
            }
            else
            {
                LengthInput lengthInput = new LengthInput("DistanceTo.Distance");
                lengthInput.GetLengthEvent += () => value;
                lengthInput.SetLengthEvent += (double length) => { value = length; return Refresh(); };
                valueInput = lengthInput;
            }
            // the values forward, symmetric and backward correspond to the values of DistanceMode
            MultipleChoiceInput modeInput = new MultipleChoiceInput("DistanceTo.Mode", "DistanceTo.Mode.Values", (int)mode);
            modeInput.Optional = true;
            modeInput.SetChoiceEvent += (int val) => { mode = (DistanceMode)val; Refresh(); };

            if (hasMode) SetInput(valueInput, modeInput);
            else SetInput(valueInput);
            base.OnSetAction();
            feedback.Attach(CurrentMouseView);
            ShowFeedback(parametricPath);
        }

        private bool Refresh()
        {
            result = modify(value, mode);
            ParametricPath? modified = result == null ? null : ParametricPath.Create(result);
            ShowFeedback(modified ?? parametricPath);
            return result != null;
        }

        private void ShowFeedback(ParametricPath toShow)
        {
            feedback.Clear();
            if (result != null) feedback.CreatedObjects.Add(result);
            addFeedback(feedback, toShow, mode, CurrentMouseView);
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
                target.Apply(result, Frame.Project);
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
