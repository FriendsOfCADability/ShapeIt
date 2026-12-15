using CADability.Attribute;
using CADability.Curve2D;
using CADability.UserInterface;
using System;
using System.Collections.Generic;
using System.Text;

namespace CADability.GeoObject
{
    /// <summary>
    /// A helical swept surface, defined by a curve to be swept, the pitch and the axis
    /// Parameter u : along the curve
    /// Parameter v : along the helix
    /// </summary>
    public class HelicalSweepSurface : ISurfaceImpl, IJsonSerialize
    {
        private ICurve curve;
        private double pitch;
        private Axis axis;

        public HelicalSweepSurface(ICurve curve, double pitch, Axis axis)
        {
            this.curve = curve;
            this.pitch = pitch;
            this.axis = axis.Normalized;
        }
        protected HelicalSweepSurface() { } // for IJsonSerialize
        private double K => pitch / (2.0 * Math.PI);  // per radiant
        private static GeoVector RotateVectorAroundUnitAxis(GeoVector x, GeoVector aUnit, double cos, double sin)
        {
            // Rodrigues: x' = x*cos + (a×x)*sin + a*(a·x)*(1-cos)
            GeoVector ax = aUnit ^ x;            // Cross
            double adx = aUnit * x;              // Dot (oder aUnit.Dot(x))
            return cos * x + sin * ax + (adx * (1.0 - cos)) * aUnit;
        }

        public override ICurve FixedU(double u, double vmin, double vmax)
        {
            // The coordinate system of the HelicalCurve must be built at v==0, not at v==vmin: its x-axis is the
            // reference for the angle 0 and its origin is the point on the axis where the height is 0. Both refer to
            // the parameter which is passed as the start parameter of the helix, and that is v.
            GeoPoint pointAtV0 = PointAt(new GeoPoint2D(u, 0.0));
            GeoPoint axisPoint = Geometry.DropPL(pointAtV0, axis.Location, axis.Direction);
            GeoVector xAxis = pointAtV0 - axisPoint;
            if (xAxis.IsNullVector())
            {   // this part of the profile lies on the axis: the swept curve degenerates to a straight line
                return Line.TwoPoints(PointAt(new GeoPoint2D(u, vmin)), PointAt(new GeoPoint2D(u, vmax)));
            }
            Plane pln = new Plane(axisPoint, xAxis, axis.Direction ^ xAxis);
            HelicalCurve helicalCurve = HelicalCurve.Construct();
            helicalCurve.SetHelix(pln, xAxis.Length, pitch, vmin, vmax - vmin);
            return helicalCurve;
        }

        public override ICurve FixedV(double v, double umin, double umax)
        {
            GeoVector offset = (K * v) * axis.Direction;

            ModOp rot = ModOp.Rotate(axis.Location, axis.Direction, new SweepAngle(v));
            ModOp tra = ModOp.Translate(offset);

            ICurve fv = curve.CloneModified(tra * rot);
            fv.Trim(umin, umax);
            return fv;
        }

        /// <summary>
        /// Overrides <see cref="CADability.GeoObject.ISurfaceImpl.GetModified (ModOp)"/>.
        /// The parametrization is kept: PointAt(uv) of the result is m * PointAt(uv). This is exact for similarity
        /// transformations (rigid motions, uniform scaling and reflections) and for scaling along the axis. Other
        /// modifications do not map a screw motion onto a screw motion.
        /// </summary>
        public override ISurface GetModified(ModOp m)
        {
            GeoVector modifiedDirection = m * axis.Direction; // axis is normalized, so the length is the scaling along the axis
            double modifiedPitch = pitch * modifiedDirection.Length;
            if (m.Determinant < 0.0)
            {   // A reflection inverts the sense of rotation. Rotating around the opposite direction instead keeps the v parameter.
                // The advance still has to follow the modified direction, hence the pitch changes its sign and thereby the handedness.
                modifiedDirection = -modifiedDirection;
                modifiedPitch = -modifiedPitch;
            }
            HelicalSweepSurface res = new HelicalSweepSurface(curve.CloneModified(m), modifiedPitch, new Axis(m * axis.Location, modifiedDirection));
            res.Domain = this.Domain;
            return res;
        }
        public override ModOp2D ReverseOrientation()
        {
            curve.Reverse();
            return new ModOp2D(-1, 0, 1, 0, 1, 0);
        }
        public override ISurface Clone()
        {
            HelicalSweepSurface res = new HelicalSweepSurface(curve.Clone(), pitch, axis);
            res.Domain = this.Domain;
            return res;
        }

        public override IPropertyEntry GetPropertyEntry(IFrame frame)
        {
            return new GroupProperty("HelicalSweptSurface", new IPropertyEntry[0]);
        }
        public override void GetSafeParameterSteps(double umin, double umax, double vmin, double vmax, out double[] intu, out double[] intv)
        {
            intu = curve.GetSavePositions();
            int vnum = (int)Math.Max(2, Math.Ceiling((vmax - vmin) / Math.PI * 2)); // 4 divisions per round
            intv = new double[vnum];
            for (int i = 0; i < vnum; i++)
            {
                intv[i] = vmin + (vmax - vmin) * i / (vnum - 1);
            }
        }
        public override GeoPoint PointAt(GeoPoint2D uv)
        {
            double u = uv.x;
            double v = uv.y;

            double cos = Math.Cos(v);
            double sin = Math.Sin(v);

            // Kurve
            GeoPoint cu = curve.PointAt(u);

            // r = C(u) - A
            GeoVector r = cu - axis.Location;

            // rRot = Rv(r)
            GeoVector rRot = RotateVectorAroundUnitAxis(r, axis.Direction, cos, sin);

            // location = A + rRot + k*v*a
            return axis.Location + rRot + (K * v) * axis.Direction;
        }

        public override GeoVector UDirection(GeoPoint2D uv)
        {
            double u = uv.x;
            double v = uv.y;

            double cos = Math.Cos(v);
            double sin = Math.Sin(v);

            // Kurve
            GeoPoint cu = curve.PointAt(u);
            GeoVector c1 = curve.DirectionAt(u);

            // du = Rv(C'(u))
            return RotateVectorAroundUnitAxis(c1, axis.Direction, cos, sin);
        }

        public override GeoVector VDirection(GeoPoint2D uv)
        {
            double u = uv.x;
            double v = uv.y;

            double cos = Math.Cos(v);
            double sin = Math.Sin(v);

            // Kurve
            GeoPoint cu = curve.PointAt(u);

            // r = C(u) - A
            GeoVector r = cu - axis.Location;

            // rRot = Rv(r)
            GeoVector rRot = RotateVectorAroundUnitAxis(r, axis.Direction, cos, sin);

            // dv = a × rRot + k*a
            return (axis.Direction ^ rRot) + K * axis.Direction;

        }

        public override void DerivativeAt(GeoPoint2D uv, out GeoPoint location, out GeoVector du, out GeoVector dv)
        {
            double u = uv.x;
            double v = uv.y;

            double cos = Math.Cos(v);
            double sin = Math.Sin(v);

            // Kurve
            GeoPoint cu = curve.PointAt(u);
            GeoVector c1 = curve.DirectionAt(u);

            // r = C(u) - A
            GeoVector r = cu - axis.Location; // falls GeoPoint-GeoPoint => GeoVector

            // rRot = Rv(r)
            GeoVector rRot = RotateVectorAroundUnitAxis(r, axis.Direction, cos, sin);

            // location = A + rRot + k*v*a
            location = axis.Location + rRot + (K * v) * axis.Direction;

            // du = Rv(C'(u))
            du = RotateVectorAroundUnitAxis(c1, axis.Direction, cos, sin);

            // dv = a × rRot + k*a
            dv = (axis.Direction ^ rRot) + K * axis.Direction;
        }

        public override void Derivative2At(GeoPoint2D uv,
            out GeoPoint location,
            out GeoVector du, out GeoVector dv,
            out GeoVector duu, out GeoVector dvv, out GeoVector duv)
        {
            double u = uv.x;
            double v = uv.y;

            double cos = Math.Cos(v);
            double sin = Math.Sin(v);

            // Kurve + Ableitungen
            GeoPoint cu;
            GeoVector c1, c2;
            if (!curve.TryPointDeriv2At(u, out cu, out c1, out c2))
            {
                // Fallback: wenn 2. Ableitung nicht verfügbar ist
                cu = curve.PointAt(u);
                c1 = curve.DirectionAt(u);
                c2 = GeoVector.NullVector; // oder 0
            }

            GeoVector r = cu - axis.Location;
            GeoVector rRot = RotateVectorAroundUnitAxis(r, axis.Direction, cos, sin);

            location = axis.Location + rRot + (K * v) * axis.Direction;

            du = RotateVectorAroundUnitAxis(c1, axis.Direction, cos, sin);
            dv = (axis.Direction ^ rRot) + K * axis.Direction;

            duu = RotateVectorAroundUnitAxis(c2, axis.Direction, cos, sin);

            // dvv = a × (a × rRot)
            dvv = axis.Direction ^ (axis.Direction ^ rRot);

            // duv = a × du
            duv = axis.Direction ^ du;
        }
        public override bool IsUPeriodic => false;
        public override bool IsVPeriodic => false;

        public override bool SameGeometry(BoundingRect thisBounds, ISurface other, BoundingRect otherBounds, double precision, out ModOp2D firstToSecond)
        {
            if (other is HelicalSweepSurface hs)
            {
                if (Precision.SameAxis(axis, hs.axis) && Math.Abs(pitch - hs.pitch) < precision)
                {
                    if (curve.SameGeometry(hs.curve, precision))
                    {
                        // The curves may run in opposite directions, ReverseOrientation() reverses the curve. Then the two
                        // surfaces are oppositely oriented, which is essential e.g. for overlapping faces in a BooleanOperation.
                        double sameDirection = 0.0, oppositeDirection = 0.0;
                        foreach (double u in new[] { 0.0, 0.25, 1.0 }) // 0.25: a closed curve cannot be decided by its ends
                        {
                            GeoPoint p = curve.PointAt(u);
                            sameDirection += p | hs.curve.PointAt(u);
                            oppositeDirection += p | hs.curve.PointAt(1.0 - u);
                        }
                        firstToSecond = sameDirection <= oppositeDirection ? ModOp2D.Identity : new ModOp2D(-1, 0, 1, 0, 1, 0);
                        return true;
                    }
                    // there is still the possibility that the surfaces are identical, and the curves are helically shifted
                }
            }
            firstToSecond = ModOp2D.Null;
            return false;
        }
        public override GeoPoint2D PositionOf(GeoPoint p)
        {   // when p is close to the surface, we can intersect the curve with the cylinder around the axis and through p
            // then we know the u-parameter.
            // p may also be some distance away from the surface (e.g. a point on the spine of a fillet), then this is the start
            // position for the foot point. The intersection also yields points on the extension of the curve (a line meets the
            // cylinder a second time on the opposite side of the axis), and the surface extended that far may pass closer to p
            // than the real one. So positions on the curve itself are preferred, unless p lies exactly on the extended surface.
            GeoPoint pa = Geometry.DropPL(p, axis.Location, axis.Direction);
            GeoVector dirx = (p - pa);
            GeoVector diry = dirx ^ axis.Direction;
            diry.Length = dirx.Length;

            CylindricalSurface cs = new CylindricalSurface(axis.Location, dirx, diry, axis.Direction);
            cs.Intersect(curve, domain, out GeoPoint[] ips, out GeoPoint2D[] uv, out double[] u);
            if (ips.Length > 0)
            {
                // now find the point with the right v-parameter
                int bestRank = int.MaxValue;
                double bestValue = double.MaxValue;
                int bestIndex = -1;
                GeoPoint2D bestuv = GeoPoint2D.Origin;
                Plane pln = new Plane(axis.Location, axis.Direction);
                for (int i = 0; i < ips.Length; i++)
                {
                    // the angle from the curve to p is v modulo 2*PI, the distance along the axis selects the turn
                    GeoVector toCurve = ips[i] - Geometry.DropPL(ips[i], axis.Location, axis.Direction);
                    double angle = Math.Atan2((toCurve ^ dirx) * axis.Direction, toCurve * dirx);
                    double dv = pln.Distance(p) - pln.Distance(ips[i]);
                    double v = angle + 2.0 * Math.PI * Math.Round(dv / pitch - angle / (2.0 * Math.PI));
                    double d = PointAt(new GeoPoint2D(u[i], v)) | p;
                    double outside = Math.Max(0.0, Math.Max(-u[i], u[i] - 1.0)); // how far on the extension of the curve
                    bool onCurve = outside < 1e-6;
                    int rank; // the smaller, the better, the value decides between positions of the same rank
                    if (d < Precision.eps) rank = onCurve ? 0 : 1;
                    else rank = onCurve ? 2 : 3;
                    double value = onCurve ? d : outside;
                    if (rank < bestRank || (rank == bestRank && value < bestValue))
                    {
                        bestRank = rank;
                        bestValue = value;
                        bestIndex = i;
                        bestuv = new GeoPoint2D(u[i], v);
                    }
                }
                if (bestIndex >= 0)
                {
                    if (SurfaceIntersectionNewton.FootPoint(this, p, ref bestuv, out double _)
                        || BoxedSurfaceExtension.PositionOfLM(this, p, ref bestuv, out double _)) // only where Newton fails
                    {
                        return bestuv;
                    }
                }
            }

            return base.PositionOf(p);
        }
        public void GetObjectData(IJsonWriteData data)
        {
            data.AddProperty("Curve", curve);
            data.AddProperty("Pitch", pitch);
            data.AddProperty("Axis", axis);
        }
        public void SetObjectData(IJsonReadData data)
        {
            curve = data.GetProperty<ICurve>("Curve");
            pitch = data.GetDoubleProperty("Pitch");
            axis = data.GetProperty<Axis>("Axis");
        }

    }
}
