using CADability;
using CADability.GeoObject;
using System.Runtime.CompilerServices;
using Path = CADability.GeoObject.Path;

namespace ShapeIt
{
    /// <summary>
    /// The object in the model, which is modified by the path actions: a path or a polyline. A polyline is replaced by a path
    /// as soon as it is modified.
    /// </summary>
    internal sealed class PathTarget
    {
        // connects a polyline and the path, by which it has been replaced, in both directions. Needed for undo and redo.
        private static readonly ConditionalWeakTable<IGeoObject, IGeoObject> counterparts = new ConditionalWeakTable<IGeoObject, IGeoObject>();

        private IGeoObject geoObject;

        private PathTarget(IGeoObject geoObject)
        {
            this.geoObject = geoObject;
        }

        /// <summary>Returns null, if the object is neither a path nor a polyline</summary>
        public static PathTarget? Create(object? geoObject)
        {
            return geoObject is Path || geoObject is Polyline ? new PathTarget((IGeoObject)geoObject) : null;
        }

        /// <summary>The path or polyline in the model. This is another object after a polyline has been modified</summary>
        public IGeoObject GeoObject => geoObject = Current(geoObject);

        /// <summary>Returns null, if this kind of path is not supported</summary>
        public ParametricPath? CreateParametricPath()
        {
            return ParametricPath.Create(GeoObject is Polyline polyline ? polyline.ToPath() : (Path)GeoObject);
        }

        /// <summary>
        /// Changes the object in the model as a single undo step
        /// </summary>
        /// <param name="result">The new geometry</param>
        public void Apply(Path result, Project project)
        {
            using (project.Undo.UndoFrame)
            {
                if (GeoObject is Polyline polyline)
                {
                    Path? path = ReplaceByPath(polyline);
                    if (path == null) return;
                    geoObject = path;
                }
                geoObject.CopyGeometry(result);
            }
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
        /// If the object is no longer in the model, because a polyline has been replaced by a path or this has been undone, the
        /// object which is in the model instead is returned. Otherwise returns the provided object.
        /// </summary>
        public static IGeoObject Current(IGeoObject geoObject)
        {
            if (!(geoObject.Owner is Model) && counterparts.TryGetValue(geoObject, out IGeoObject? other) && other.Owner is Model) return other;
            return geoObject;
        }
    }
}
