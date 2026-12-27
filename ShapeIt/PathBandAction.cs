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
    /// Modifies a band in a planar path: either its width, see <see cref="ParametricPath.ModifyBandWidth"/>, or its length or the angle of a bend at the
    /// selected position, see <see cref="ParametricPath.ModifyTelescope"/>.
    /// </summary>
    internal class PathBandAction : ConstructAction
    {
        private readonly Path path; // the path in the model, which will be modified
        private readonly ParametricPath parametricPath; // for the original geometry of the path
        private readonly bool isAngle;
        private readonly Func<double, DistanceMode, Path?> modify;
        private readonly Action<Feedback, ParametricPath, DistanceMode, IView> addFeedback;
        private double value; // length or angle in radians
        private DistanceMode mode;
        private Path? result; // the modified path or null, if there is no valid result
        private readonly Feedback feedback;

        private PathBandAction(Path path, ParametricPath parametricPath, double value, bool isAngle, DistanceMode mode,
            Func<double, DistanceMode, Path?> modify, Action<Feedback, ParametricPath, DistanceMode, IView> addFeedback)
        {
            this.path = path;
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
        /// <param name="path">The path in the model</param>
        /// <param name="parametricPath">Created from this path</param>
        /// <param name="band">The band in <paramref name="parametricPath"/></param>
        public static PathBandAction Width(Path path, ParametricPath parametricPath, ParametricPath.Band band)
        {
            return new PathBandAction(path, parametricPath, band.Width, false, DistanceMode.Symmetric,
                (width, mode) => parametricPath.ModifyBandWidth(band, width, mode),
                (feedback, toShow, mode, vw) => PathFeedback.AddBand(feedback, toShow, band, mode, vw));
        }

        /// <summary>Extends the path like a telescope or modifies the angle of a bend</summary>
        /// <param name="path">The path in the model</param>
        /// <param name="parametricPath">Created from this path</param>
        /// <param name="telescope">The position in <paramref name="parametricPath"/></param>
        public static PathBandAction Telescope(Path path, ParametricPath parametricPath, ParametricPath.Telescope telescope)
        {
            return new PathBandAction(path, parametricPath, telescope.Value, telescope.IsBend, DistanceMode.MoveSecond,
                (value, mode) => parametricPath.ModifyTelescope(telescope, value, mode),
                (feedback, toShow, mode, vw) => PathFeedback.AddTelescope(feedback, toShow, telescope, mode, vw));
        }

        public override string GetID()
        {
            return "Constr.Path.Band";
        }

        public override void OnSetAction()
        {
            base.TitleId = "Constr.Path.Band";
            InputObject valueInput;
            if (isAngle)
            {
                AngleInput angleInput = new AngleInput("Path.Band.Angle");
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

            SetInput(valueInput, modeInput);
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
