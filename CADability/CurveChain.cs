using System;
using System.Collections.Generic;
using System.Linq;

namespace CADability.GeoObject
{
    /// <summary>
    /// A curve together with all the curves, which are connected to it directly or via other curves, as an unambiguous path.
    /// </summary>
    public class CurveChain
    {
        private CurveChain(Path path, ICurve[] members, int firstIndex, int indexCount)
        {
            Path = path;
            Members = members;
            FirstIndex = firstIndex;
            IndexCount = indexCount;
        }

        /// <summary>
        /// The path made from clones of the <see cref="Members"/>. Polylines and paths are decomposed, so it only contains simple curves.
        /// It has the orientation and the attributes of the start curve.
        /// </summary>
        public Path Path { get; }
        /// <summary>The original, unchanged curves in the order of the path</summary>
        public IReadOnlyList<ICurve> Members { get; }
        /// <summary>The index of the first curve in <see cref="Path"/>, which belongs to the start curve</summary>
        public int FirstIndex { get; }
        /// <summary>The number of curves in <see cref="Path"/>, which belong to the start curve</summary>
        public int IndexCount { get; }

        /// <summary>
        /// Follows the connections at both ends of <paramref name="start"/>. The path is unambiguous, if at each of its vertices
        /// there are not more than two ends of curves.
        /// </summary>
        /// <param name="start">The curve to start with</param>
        /// <param name="candidates">The curves which may be connected, may contain the start curve. Closed curves are ignored</param>
        /// <returns>The chain or null, if the start curve is closed, not connected or the path is ambiguous</returns>
        public static CurveChain Create(ICurve start, IEnumerable<ICurve> candidates)
        {
            if (start == null || !IsUsable(start)) return null;
            // all ends of all curves, sorted by x, to quickly find the ends at a certain point
            List<(GeoPoint point, ICurve curve, bool atEnd)> ends = new List<(GeoPoint, ICurve, bool)>();
            foreach (ICurve curve in new HashSet<ICurve>(candidates) { start })
            {
                if (!IsUsable(curve)) continue;
                ends.Add((curve.StartPoint, curve, false));
                ends.Add((curve.EndPoint, curve, true));
            }
            ends.Sort((a, b) => a.point.x.CompareTo(b.point.x));

            LinkedList<(ICurve curve, bool reversed)> chain = new LinkedList<(ICurve, bool)>();
            chain.AddFirst((start, false));
            HashSet<ICurve> used = new HashSet<ICurve> { start };
            bool closed = false;
            foreach (bool forward in new[] { true, false })
            {
                if (closed) break;
                ICurve last = start;
                bool lastAtEnd = forward; // the open end of the last curve
                while (true)
                {
                    if (!FindOther(ends, last, lastAtEnd, out ICurve next, out bool nextAtEnd)) return null;
                    if (next == null) break; // no more connection
                    if (next == start && nextAtEnd != forward)
                    {   // back at the other end of the start curve
                        closed = true;
                        break;
                    }
                    if (!used.Add(next)) return null;
                    // when following forward, the next curve must begin at the common point, when following backward it must end there
                    if (forward) chain.AddLast((next, nextAtEnd));
                    else chain.AddFirst((next, !nextAtEnd));
                    last = next;
                    lastAtEnd = !nextAtEnd;
                }
            }
            if (chain.Count < 2) return null;

            List<ICurve> curves = new List<ICurve>();
            int firstIndex = 0, indexCount = 0;
            foreach ((ICurve curve, bool reversed) in chain)
            {
                ICurve clone = curve.Clone();
                if (reversed) clone.Reverse();
                int before = curves.Count;
                AddSimpleCurves(curves, clone);
                if (curve == start)
                {
                    firstIndex = before;
                    indexCount = curves.Count - before;
                }
            }
            Path path = Path.Construct();
            if (!path.Set(curves.ToArray())) return null;
            path.CopyAttributes(start as IGeoObject);
            return new CurveChain(path, chain.Select(c => c.curve).ToArray(), firstIndex, indexCount);
        }

        private static bool IsUsable(ICurve curve)
        {
            return !curve.IsClosed && curve.Length > Precision.eps;
        }

        /// <summary>
        /// Finds the only other end at the provided end of the curve
        /// </summary>
        /// <returns>false, if there is more than one</returns>
        private static bool FindOther(List<(GeoPoint point, ICurve curve, bool atEnd)> ends, ICurve curve, bool atEnd, out ICurve other, out bool otherAtEnd)
        {
            other = null;
            otherAtEnd = false;
            GeoPoint point = atEnd ? curve.EndPoint : curve.StartPoint;
            int low = 0, high = ends.Count;
            while (low < high)
            {
                int middle = (low + high) / 2;
                if (ends[middle].point.x < point.x - Precision.eps) low = middle + 1;
                else high = middle;
            }
            for (int i = low; i < ends.Count && ends[i].point.x <= point.x + Precision.eps; i++)
            {
                if ((ends[i].curve == curve && ends[i].atEnd == atEnd) || !Precision.IsEqual(ends[i].point, point)) continue;
                if (other != null) return false;
                other = ends[i].curve;
                otherAtEnd = ends[i].atEnd;
            }
            return true;
        }

        private static void AddSimpleCurves(List<ICurve> addTo, ICurve curve)
        {
            if (curve.IsComposed)
            {
                foreach (ICurve subCurve in curve.SubCurves) AddSimpleCurves(addTo, subCurve);
            }
            else if (curve.Length > Precision.eps) addTo.Add(curve);
        }
    }
}
