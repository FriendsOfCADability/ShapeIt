using CADability;
using CADability.Actions;
using CADability.GeoObject;
using CADability.UserInterface;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;

namespace ShapeIt
{
    /// <summary>
    /// This class is the interactive way (<seealso cref="ConstructAction"/>) to define a <see cref="ParametricRadiusProperty"/>.
    /// It is constructed with a list of faces, which have a Radius-property. The input of a radius or diameter creates a <see cref="Parametric"/> for this
    /// shell and calls <see cref="Parametric.ModifyRadius(IEnumerable{Face}, double)"/> or <see cref="Parametric.ModifyFilletRadius(Face[], double)"/> to
    /// apply these changes. Also a <see cref="ParametricRadiusProperty"/> is created. If a name is provided for this property, it will be attached to the shell,
    /// so it can later be modified in the property grid of the solid, which wraps the shell.
    /// </summary>
    public class ParametricsRadiusAction : ConstructAction
    {
        private Face[] facesWithRadius;
        private Face[] arrowFaces; // the faces at which the dimension arrow is displayed, a connected subset of facesWithRadius
        private IFrame frame;
        private bool diameter;
        private Shell shell;
        private LengthInput radiusInput;
        private LengthInput diameterInput;
        private Shell result;
        private bool validResult;
        private double? enteredRadius; // the last radius entered by the user, valid or not, null: nothing entered yet
        private bool useRadius;
        private bool isFillet;
        private string parametricsName;
        private ParametricRadiusProperty parametricProperty;
        private BooleanInput preserveInput;
        private Feedback feedback; // to display the feedback
        private GeoPoint touchingPoint;

        /// <summary>
        /// Create the action for the provided faces, which all get the same new radius. The faces must belong to the same shell but don't have to be connected.
        /// </summary>
        /// <param name="facesWithRadius">the faces to modify</param>
        /// <param name="frame">the frame</param>
        /// <param name="useRadius">true: input of the radius, false: input of the diameter</param>
        /// <param name="touchingPoint">where to display the dimension arrow</param>
        /// <param name="arrowFaces">the faces to which the dimension arrow refers. Necessary when <paramref name="facesWithRadius"/>
        /// are not connected, otherwise the arrow would show the distance of two different cylinders. Default: all faces</param>
        public ParametricsRadiusAction(Face[] facesWithRadius, IFrame frame, bool useRadius, GeoPoint touchingPoint, Face[] arrowFaces = null)
        {
            this.frame = frame;
            this.useRadius = useRadius;
            diameter = !useRadius;
            shell = facesWithRadius[0].Owner as Shell;
            // Prametrics class has a problem with subdevided edges, which are connected in CombineConnectedFaces via CombineConnectedSameSurfaceEdges
            // we call this here, because during the action there is a problem with changing a GeoObject of the model and continuous changes.
            if (!shell.State.HasFlag(Shell.ShellFlags.FacesCombined)) shell.CombineConnectedFaces();
            // combining may have removed some of the faces from the shell, the faces they have been merged with are also in the list
            this.facesWithRadius = StillInShell(facesWithRadius);
            this.arrowFaces = arrowFaces == null ? this.facesWithRadius : StillInShell(arrowFaces);
            facesWithRadius = this.facesWithRadius;
            isFillet = facesWithRadius[0].IsFillet();
            this.touchingPoint = touchingPoint;
            feedback = new Feedback();
        }

        private Face[] StillInShell(Face[] faces)
        {
            HashSet<Face> shellFaces = new HashSet<Face>(shell.Faces);
            Face[] res = faces.Where(f => shellFaces.Contains(f)).ToArray();
            return res.Length > 0 ? res : faces;
        }

        /// <summary>
        /// Checks whether the radius of all the provided faces can be modified together: all faces must be cylindrical, belong to the same shell,
        /// have the same radius, be either all outside (boss) or all inside (hole) faces and be either all fillets or none of them.
        /// </summary>
        /// <param name="faces">the faces to check</param>
        /// <param name="areFillets">true, if all faces are fillets</param>
        /// <returns>true, if the faces have these properties in common</returns>
        public static bool HaveCommonRadius(IEnumerable<Face> faces, out bool areFillets)
        {
            areFillets = false;
            Face first = null;
            double radius = 0.0;
            bool outside = false;
            foreach (Face face in faces)
            {
                if (!(face.Surface is ICylinder cylinder) || !(face.Owner is Shell)) return false;
                if (first == null)
                {
                    first = face;
                    radius = cylinder.Radius;
                    outside = IsOutside(face, cylinder);
                    areFillets = face.IsFillet();
                }
                else if (face.Owner != first.Owner || !Precision.IsEqual(cylinder.Radius, radius)
                    || IsOutside(face, cylinder) != outside || face.IsFillet() != areFillets) return false;
            }
            return first != null;
        }

        /// <summary>
        /// The normal of a face in a shell points away from the material: is it directed away from the axis of the cylinder?
        /// </summary>
        private static bool IsOutside(Face face, ICylinder cylinder)
        {
            GeoPoint2D uv = face.Domain.GetCenter();
            GeoPoint p = face.Surface.PointAt(uv);
            Axis axis = cylinder.Axis;
            return face.Surface.GetNormal(uv) * (p - Geometry.DropPL(p, axis.Location, axis.Direction)) > 0;
        }

        public override string GetID()
        {
            return "MenuId.Parametrics.Cylinder";
        }
        public override void OnSetAction()
        {
            if (useRadius) base.TitleId = "Constr.Parametrics.Cylinder.Radius";
            else base.TitleId = "Constr.Parametrics.Cylinder.Diameter";
            List<InputObject> actionInputs = new List<InputObject>();

            if (useRadius)
            {
                radiusInput = new LengthInput("Parametrics.Cylinder.Radius");
                radiusInput.GetLengthEvent += RadiusInput_GetLength;
                radiusInput.SetLengthEvent += RadiusInput_SetLength;
                // radiusInput.Optional = diameter;
                actionInputs.Add(radiusInput);
            }
            else
            {
                diameterInput = new LengthInput("Parametrics.Cylinder.Diameter");
                diameterInput.GetLengthEvent += DiameterInput_GetLength;
                diameterInput.SetLengthEvent += DiameterInput_SetLength;
                // diameterInput.Optional = !diameter;
                actionInputs.Add(diameterInput);
            }

            SeparatorInput separator = new SeparatorInput("Parametrics.AssociateParametric");
            actionInputs.Add(separator);
            StringInput nameInput = new StringInput("Parametrics.ParametricsName");
            nameInput.SetStringEvent += NameInput_SetStringEvent;
            nameInput.GetStringEvent += NameInput_GetStringEvent;
            nameInput.Optional = true;
            actionInputs.Add(nameInput);

            preserveInput = new BooleanInput("Parametrics.PreserveValue", "YesNo.Values", false);
            actionInputs.Add(preserveInput);
            SetInput(actionInputs.ToArray());
            base.OnSetAction();
            GeoObjectList arrow = FeedbackArrow.MakeLengthArrow(shell, arrowFaces[0], arrowFaces[arrowFaces.Length - 1], null, GeoVector.NullVector, touchingPoint, base.CurrentMouseView, FeedbackArrow.ArrowFlags.firstRed | FeedbackArrow.ArrowFlags.secondRed);
            feedback.Arrows.AddRange(arrow);
            feedback.ShadowFaces.AddRange(facesWithRadius);
            feedback.Attach(CurrentMouseView);
            feedback.Refresh();
            validResult = false;
        }
        private string NameInput_GetStringEvent()
        {
            if (parametricsName == null) return string.Empty;
            else return parametricsName;
        }

        private void NameInput_SetStringEvent(string val)
        {
            parametricsName = val;
        }
        private bool RadiusInput_SetLength(double length)
        {
            enteredRadius = length;
            return ApplyRadius(length);
        }

        /// <summary>
        /// Calculates the shell with the new radius and updates the feedback
        /// </summary>
        private bool ApplyRadius(double length)
        {
            validResult = false;
            feedback.Clear();
            if (shell != null && length > 0.0)
            {
                GeoObjectList arrow;
                Parametric pm = new Parametric(shell);
                bool ok = false;
                if (isFillet) ok = pm.ModifyFilletRadius(facesWithRadius, length);
                else ok = pm.ModifyRadius(facesWithRadius, length);
                if (ok)
                {
                    pm.GetDictionaries(out Dictionary<Face, Face> modifiedFaces, out _, out _);
                    // ModifyFilletRadius skips the fillets it cannot handle, but either all or none of the faces should be modified
                    ok = facesWithRadius.All(f => !(modifiedFaces[f].Surface is ICylinder cyl) || Precision.IsEqual(cyl.Radius, length));
                }
                if (ok)
                {
                    if (pm.Apply())
                    {
                        result = pm.Result();
                        if (result != null)
                        {
                            validResult = true;
                            pm.GetDictionaries(out Dictionary<Face, Face> faceDict, out Dictionary<Edge, Edge> edgeDict, out Dictionary<Vertex, Vertex> vertexDict);
                            parametricProperty = new ParametricRadiusProperty("", Extensions.LookUp(facesWithRadius, faceDict), diameter, pm.GetAffectedObjects());

                            arrow = FeedbackArrow.MakeLengthArrow(shell, faceDict[arrowFaces[0]], faceDict[arrowFaces[arrowFaces.Length - 1]], null, GeoVector.NullVector, touchingPoint, base.CurrentMouseView, FeedbackArrow.ArrowFlags.firstRed | FeedbackArrow.ArrowFlags.secondRed);
                            feedback.Arrows.AddRange(arrow);
                            feedback.ShadowFaces.AddRange(Extensions.LookUp(facesWithRadius, faceDict));
                            feedback.Refresh();

                            return true;
                        }
                    }
                }
                arrow = FeedbackArrow.MakeLengthArrow(shell, arrowFaces[0], arrowFaces[arrowFaces.Length - 1], null, GeoVector.NullVector, touchingPoint, base.CurrentMouseView, FeedbackArrow.ArrowFlags.firstRed | FeedbackArrow.ArrowFlags.secondRed);
                feedback.Arrows.AddRange(arrow);
                feedback.ShadowFaces.AddRange(facesWithRadius);
                feedback.Refresh();
                return false;
            }
            feedback.Refresh();
            return false;
        }

        private double RadiusInput_GetLength()
        {
            if (validResult && enteredRadius.HasValue) return enteredRadius.Value;
            return OriginalRadius();
        }

        private double OriginalRadius()
        {
            if (facesWithRadius[0].Surface is ICylinder cyl) return cyl.Radius; // we only have round cylinders here
            else return 0.0;
        }
        private bool DiameterInput_SetLength(double length)
        {
            bool ok = RadiusInput_SetLength(length / 2.0);
            if (ok) return true;
            else
            {
                diameterInput.SetError(StringTable.GetString("Parametrics.InvalidPropertyValue", StringTable.Category.label));
                return false;
            }
        }

        private double DiameterInput_GetLength()
        {
            return 2.0 * RadiusInput_GetLength();
        }

        public override void OnDone()
        {
            feedback.Clear();
            feedback.Refresh();
            if (validResult)
            {
                using (Frame.Project.Undo.UndoFrame)
                {
                    Solid sld = shell.Owner as Solid;
                    if (sld != null)
                    {   // the shell was part of a Solid
                        IGeoObjectOwner owner = sld.Owner; // Model or Block
                        owner.Remove(sld);
                        Solid replacement = Solid.MakeSolid(result);
                        owner.Add(replacement);
                        if (!string.IsNullOrEmpty(parametricsName) && parametricProperty != null)
                        {
                            parametricProperty.Name = parametricsName;
                            parametricProperty.Preserve = preserveInput.Value;
                            replacement.Shells[0].AddParametricProperty(parametricProperty);
                        }
                    }
                    else
                    {
                        IGeoObjectOwner owner = shell.Owner;
                        owner.Remove(shell);
                        owner.Add(result);
                    }
                }
            }
            base.OnDone();
        }
        public override void OnRemoveAction()
        {
            feedback.Detach();
            base.OnRemoveAction();
        }
        public override void OnDisplayChanged(DisplayChangeArg d)
        {
            // the position and size of the arrows should change, but the radius already entered must be kept
            ApplyRadius(enteredRadius ?? OriginalRadius());
            base.OnDisplayChanged(d);
        }

    }
}
