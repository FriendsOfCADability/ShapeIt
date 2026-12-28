using CADability;
using CADability.GeoObject;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using Path = CADability.GeoObject.Path;

namespace ShapeIt
{
    /// <summary>
    /// The object in the model, which is modified by the path actions: a path, a polyline or a line, arc or polyline, which is
    /// connected with other curves to an unambiguous path. Polylines and connected curves are replaced by a path as soon as they
    /// are modified.
    /// </summary>
    internal sealed class PathTarget
    {
        // connects a polyline or curves and the path, by which they have been replaced, in both directions. Needed for undo and redo.
        private static readonly ConditionalWeakTable<IGeoObject, IGeoObject> counterparts = new ConditionalWeakTable<IGeoObject, IGeoObject>();

        private IGeoObject geoObject;
        private readonly IView? connectIn;
        private CurveChain? chain; // the connected curves, from which the last ParametricPath was created

        private PathTarget(IGeoObject geoObject, IView? connectIn)
        {
            this.geoObject = geoObject;
            this.connectIn = connectIn;
        }

        /// <summary>
        /// Returns null, if the object cannot be modified like a path
        /// </summary>
        /// <param name="geoObject">The object in the model</param>
        /// <param name="connectIn">If not null, a line, arc or polyline is connected with the curves, which are visible in this view</param>
        public static PathTarget? Create(object? geoObject, IView? connectIn)
        {
            bool isPath = geoObject is Path || geoObject is Polyline;
            bool isConnectable = connectIn != null && (geoObject is Line || (geoObject is Ellipse ellipse && ellipse.IsCircle));
            return isPath || isConnectable ? new PathTarget((IGeoObject)geoObject!, connectIn) : null;
        }

        /// <summary>The object in the model. This is another object after a polyline or connected curves have been modified</summary>
        public IGeoObject GeoObject => geoObject = Current(geoObject);

        /// <summary>True, if one of the objects is the target or one of the curves connected with it</summary>
        public bool IsAmong(IGeoObject[] geoObjects)
        {
            return geoObjects.Contains(GeoObject) || (chain != null && geoObjects.OfType<ICurve>().Any(chain.Members.Contains));
        }

        /// <summary>Returns null, if this kind of path is not supported or if a line or arc is not connected to an unambiguous path</summary>
        public ParametricPath? CreateParametricPath()
        {
            chain = null;
            if (GeoObject is Path path) return ParametricPath.Create(path);
            if (connectIn != null && GeoObject.Owner is Model model)
            {
                CurveChain? connected = CurveChain.Create((ICurve)GeoObject, model.OfType<IGeoObject>().Where(IsConnectable).Cast<ICurve>());
                ParametricPath? parametricPath = connected == null ? null : ParametricPath.Create(connected.Path);
                if (parametricPath != null)
                {
                    chain = connected;
                    return parametricPath;
                }
            }
            return GeoObject is Polyline polyline ? ParametricPath.Create(polyline.ToPath()) : null;
        }

        private bool IsConnectable(IGeoObject candidate)
        {
            return candidate is ICurve && !candidate.UserData.ContainsData("CADability.AxisOf")
                && (candidate.Layer == null || connectIn!.ProjectedModel == null || connectIn.ProjectedModel.IsLayerVisible(candidate.Layer));
        }

        /// <summary>
        /// Finds the curve of the path under the mouse cursor. For connected curves this is always a part of the selected object.
        /// </summary>
        /// <param name="parametricPath">The last result of <see cref="CreateParametricPath"/></param>
        /// <returns>The index of the curve or -1</returns>
        public int CurveUnderCursor(ParametricPath parametricPath, Projection.PickArea pickArea, out GeoPoint touchingPoint)
        {
            if (chain == null) return PathFeedback.CurveUnderCursor(parametricPath, pickArea, out touchingPoint);
            touchingPoint = GeoPoint.Invalid;
            int index = -1;
            double minDist = double.MaxValue;
            for (int i = chain.FirstIndex; i < chain.FirstIndex + chain.IndexCount; i++)
            {
                ICurve curve = parametricPath.Path.Curve(i);
                if (!Curves.MinDist(new Axis(pickArea.FrontCenter, pickArea.Direction), curve, out double position, out _, out double distance) || distance >= minDist) continue;
                minDist = distance;
                index = i;
                touchingPoint = curve.PointAt(position);
            }
            return index;
        }

        /// <summary>
        /// Changes the object in the model as a single undo step
        /// </summary>
        /// <param name="result">The new geometry</param>
        public void Apply(Path result, Project project)
        {
            using (project.Undo.UndoFrame)
            {
                if (!(GeoObject is Path))
                {
                    Path? path = chain != null ? ReplaceByPath(chain, geoObject) : ReplaceByPath((Polyline)geoObject);
                    if (path == null) return;
                    geoObject = path;
                    chain = null;
                }
                geoObject.CopyGeometry(result);
            }
        }

        /// <summary>
        /// Replaces the connected curves in the model by a single path with the same geometry
        /// </summary>
        /// <returns>The path or null, if the curves are no longer in the same model</returns>
        private static Path? ReplaceByPath(CurveChain chain, IGeoObject selected)
        {
            IGeoObject[] members = chain.Members.Cast<IGeoObject>().ToArray();
            if (!(selected.Owner is Model model) || members.Any(m => m.Owner != model)) return null;
            Path path = (Path)chain.Path.Clone();
            path.CopyAttributes(selected);
            foreach (IGeoObject member in members) model.Remove(member);
            model.Add(path);
            foreach (IGeoObject member in members) counterparts.AddOrUpdate(member, path);
            counterparts.AddOrUpdate(path, selected);
            return path;
        }

        /// <summary>
        /// Replaces the polyline in the model by a path with the same geometry
        /// </summary>
        /// <returns>The path or null, if the polyline is not in a model or cannot be converted</returns>
        public static Path? ReplaceByPath(Polyline polyline)
        {
            if (!(polyline.Owner is Model model)) return null;
            Path? path = polyline.ToPath();
            // the indices of the vertices must stay the same
            if (path == null || path.CurveCount != (polyline.IsClosed ? polyline.PointCount : polyline.PointCount - 1)) return null;
            model.Remove(polyline);
            model.Add(path);
            counterparts.AddOrUpdate(polyline, path);
            counterparts.AddOrUpdate(path, polyline);
            return path;
        }

        /// <summary>
        /// If the object is no longer in the model, because it has been replaced by a path or this has been undone, the
        /// object which is in the model instead is returned. Otherwise returns the provided object.
        /// </summary>
        public static IGeoObject Current(IGeoObject geoObject)
        {
            if (!(geoObject.Owner is Model) && counterparts.TryGetValue(geoObject, out IGeoObject? other) && other.Owner is Model) return other;
            return geoObject;
        }
    }
}
