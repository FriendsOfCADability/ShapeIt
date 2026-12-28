using System;
using CADability.GeoObject;

namespace CADability.Tests
{
    /// <summary>
    /// HitTest(BoundingBox, out GeoPoint2D) of the sphere, the torus and the cone (the cylinder has its own tests in
    /// CylindricalSurfaceHitTestTests). It is used by Face.HitBoundingCube to sort faces into an octtree: a missed hit loses the
    /// face in that part of the octtree, a returned point which is not on the surface or not inside the box makes the face test
    /// the wrong point.
    /// </summary>
    [TestClass]
    public class SurfaceHitTestTests
    {
        private static SphericalSurface Sphere(double radius)
            => new SphericalSurface(GeoPoint.Origin, radius * GeoVector.XAxis, radius * GeoVector.YAxis, radius * GeoVector.ZAxis);
        private static ToroidalSurface Torus(double major, double minor)
            => new ToroidalSurface(GeoPoint.Origin, GeoVector.XAxis, GeoVector.YAxis, GeoVector.ZAxis, major, minor);

        private static void AssertHit(ISurface surface, BoundingBox box)
        {
            Assert.IsTrue(surface.HitTest(box, out GeoPoint2D uv), "the surface passes through the box, but HitTest says no");
            AssertValidPoint(surface, box, uv, "");
        }
        private static void AssertValidPoint(ISurface surface, BoundingBox box, GeoPoint2D uv, string what)
        {
            GeoPoint p = surface.PointAt(uv);
            Assert.IsTrue(surface.GetDistance(p) < 1e-6, $"{what}the point {p} is not on the surface");
            BoundingBox enlarged = box;
            enlarged.Expand(1e-6 * Math.Max(1.0, box.Size));
            Assert.IsTrue(enlarged.Contains(p), $"{what}the point {p} is not inside the box");
        }

        /// <summary>Neither a corner nor an edge nor an extreme point of the sphere is in the box: missed before.</summary>
        [TestMethod]
        public void SphereSlab() => AssertHit(Sphere(10), new BoundingBox(8, 9, -20, 20, -20, 20));

        [TestMethod]
        public void SphereInsideTheBox() => AssertHit(Sphere(1), new BoundingBox(-5, 5, -5, 5, -5, 5));

        [TestMethod]
        public void SphereNoHit()
        {
            Assert.IsFalse(Sphere(10).HitTest(new BoundingBox(-3, 3, -3, 3, -3, 3), out _), "inside");
            Assert.IsFalse(Sphere(10).HitTest(new BoundingBox(8, 9, 8, 9, -1, 1), out _), "outside, close to the sphere");
        }

        /// <summary>A slab through the tube: the returned point was on the other side of the torus before.</summary>
        [TestMethod]
        public void TorusSlabThroughTheTube() => AssertHit(Torus(10, 2), new BoundingBox(9.9, 10.1, -20, 20, -5, 5));

        /// <summary>A slab across the hole, the torus only crosses the interior of its faces: missed before.</summary>
        [TestMethod]
        public void TorusSlabAcrossTheHole() => AssertHit(Torus(10, 4), new BoundingBox(-30, 30, -30, 30, 0.5, 0.6));

        [TestMethod]
        public void TorusNoHit()
        {
            Assert.IsFalse(Torus(10, 2).HitTest(new BoundingBox(-3, 3, -3, 3, -1, 1), out _), "in the hole");
            Assert.IsFalse(Torus(10, 2).HitTest(new BoundingBox(9.5, 10.5, -0.5, 0.5, -0.5, 0.5), out _), "inside the tube");
        }

        /// <summary>
        /// The spindle torus of ToroidalSolid.cdb.json: the inner sheet ("lemon") was ignored, faces on it were not found by
        /// Face.HitBoundingCube. The box contains parts of both sheets, the point must be on the one of the domain.
        /// </summary>
        [TestMethod]
        public void SpindleTorusFaceOnTheInnerSheet()
        {
            ToroidalSurface torus = new ToroidalSurface(new GeoPoint(115, 0, 0), GeoVector.ZAxis, GeoVector.XAxis, GeoVector.YAxis, 1.25, 16.25);
            Face face = Face.MakeFace(torus, new BoundingRect(-1.54, 1.97, 1.54, 4.31));
            BoundingBox box = new BoundingBox(118.79128750000001, 122.58257500000003, 11.373862500000005, 15.16515000000001,
                -7.582575000000001, -3.7912874999999997);
            Assert.IsTrue(face.HitBoundingCube(box));
        }

        /// <summary>
        /// Cubes around points of a face on either sheet of a spindle torus: the face must be hit. And the returned point of the
        /// surface must be valid, also without a domain.
        /// </summary>
        [DataTestMethod]
        [DataRow(1.97, 4.31)] // the lemon
        [DataRow(-1.6, 1.6)] // the apple
        public void SpindleTorusFaces(double vmin, double vmax)
        {
            Random random = new Random(4711);
            BoundingRect domain = new BoundingRect(0.5, vmin, 3.5, vmax);
            ToroidalSurface torus = Torus(1.25, 16.25);
            Face face = Face.MakeFace(torus.Clone(), domain);
            for (int n = 0; n < 2000; n++)
            {
                GeoPoint p = torus.PointAt(new GeoPoint2D(domain.Left + domain.Width * random.NextDouble(), domain.Bottom + domain.Height * random.NextDouble()));
                double size = 16 * Math.Pow(2, -6 * random.NextDouble());
                double x0 = p.x - size * random.NextDouble(), y0 = p.y - size * random.NextDouble(), z0 = p.z - size * random.NextDouble();
                BoundingBox box = new BoundingBox(x0, x0 + size, y0, y0 + size, z0, z0 + size);
                Assert.IsTrue(face.HitBoundingCube(box), $"case {n}: the face passes through the box, but HitBoundingCube says no");
                Assert.IsTrue(torus.HitTest(box, out GeoPoint2D uv), $"case {n}: the torus passes through the box, but HitTest says no");
                AssertValidPoint(torus, box, uv, $"case {n}: ");
            }
        }

        /// <summary>Boxes inside the lemon, between the two sheets and outside of the torus.</summary>
        [TestMethod]
        public void SpindleTorusNoHit()
        {
            ToroidalSurface torus = Torus(1.25, 16.25); // the lemon reaches to 15 in the xy-plane, the apple to 17.5
            Assert.IsFalse(torus.HitTest(new BoundingBox(-5, 5, -5, 5, -5, 5), out _), "inside the lemon");
            Assert.IsFalse(torus.HitTest(new BoundingBox(15.5, 17, -0.5, 0.5, -0.5, 0.5), out _), "between the sheets");
            Assert.IsFalse(torus.HitTest(new BoundingBox(18, 19, -1, 1, -1, 1), out _), "outside");
        }

        /// <summary>
        /// The surface passes through the cube in two separate parts, no edge or vertex of the face is in the cube, and HitTest of
        /// the surface returns a point on the part beside the face: Face.HitBoundingCube has to look at the other part, too.
        /// Each cube was built around a point of the face.
        /// </summary>
        [DataTestMethod]
        [DataRow("cylinder", -0.5410596926528644, -0.83798017594963, -0.07101854477398918, 2.314812366065947, -1, 5.944887941211875, 1,
            -9.99362974250798, 2.31752332600162, -6.520887830273085, 5.790265238236516, -3.8563611583958934, 8.454791910113707)]
        [DataRow("cone", -0.6230879062166317, 0.7193007740958745, -0.3071935180169822, 0.6423941178444745, 3, 4.724673540668876, 20,
            -3.5725986577332387, 5.990195654845203, -3.850105950169885, 5.7126883624085565, 0.7559567741357903, 10.318751086714231)]
        [DataRow("torus", -0.2582990043019785, -0.7016275096097472, 0.66407865658778, 1.3035442653594278, 0.5, 4.817921813958288, 4.209935604925237,
            0.12293696685871702, 4.905872542409733, -7.630473392373058, -2.847537816822042, -7.710256689466515, -2.9273211139154993)]
        [DataRow("lemon", 0.7245571536672171, -0.6171642004746093, 0.30679843663584266, 1.7460837246599066, 1.9656, 4.588617077371393, 4.3,
            -12.123080847823477, 4.513725518132826, -6.732052954675682, 9.904753411280621, -5.032008076562592, 11.604798289393711)]
        public void FaceOnOneOfTwoPartsInTheCube(string kind, double zx, double zy, double zz, double umin, double vmin, double umax, double vmax,
            double x0, double x1, double y0, double y1, double z0, double z1)
        {
            GeoVector z = new GeoVector(zx, zy, zz);
            GeoVector x = (z ^ new GeoVector(1, 0.1, 0.2)).Normalized;
            GeoVector y = z ^ x;
            ISurface surface = kind switch
            {
                "cylinder" => new CylindricalSurface(GeoPoint.Origin, 10 * x, 10 * y, 10 * z),
                "cone" => new ConicalSurface(GeoPoint.Origin, x, y, z, 0.5),
                "torus" => new ToroidalSurface(GeoPoint.Origin, x, y, z, 8, 3),
                _ => new ToroidalSurface(GeoPoint.Origin, x, y, z, 1.25, 16.25)
            };
            Face face = Face.MakeFace(surface, new BoundingRect(umin, vmin, umax, vmax));
            BoundingBox box = new BoundingBox(x0, x1, y0, y1, z0, z1);
            // make sure that this is the case described above
            Assert.IsTrue(face.Surface.HitTest(box, out GeoPoint2D uv));
            Assert.IsFalse(face.Contains(ref uv, true), "the returned point is on the face, this doesn't test the second part");
            Assert.IsTrue(face.HitBoundingCube(box));
        }

        /// <summary>The cube is on the cylinder, but beside the face: still no hit.</summary>
        [TestMethod]
        public void CubeBesideTheFaceIsNoHit()
        {
            CylindricalSurface cylinder = new CylindricalSurface(GeoPoint.Origin, 10 * GeoVector.XAxis, 10 * GeoVector.YAxis, 10 * GeoVector.ZAxis);
            Face face = Face.MakeFace(cylinder, new BoundingRect(0.5, -1, 2.5, 1));
            Assert.IsFalse(face.HitBoundingCube(new BoundingBox(-1, 1, -11, -9, -1, 1)), "on the opposite side");
            Assert.IsFalse(face.HitBoundingCube(new BoundingBox(-1, 1, 9, 11, 11, 13)), "above the face");
            Assert.IsTrue(face.HitBoundingCube(new BoundingBox(-1, 1, 9, 11, -1, 1)), "on the face");
        }

        /// <summary>A tilted cone, its axis passes through a slab: the point must be inside the slab.</summary>
        [TestMethod]
        public void ConeTiltedAxisThroughASlab()
        {
            GeoVector z = new GeoVector(0.5, 0, 1); z.Norm();
            GeoVector x = GeoVector.YAxis ^ z; x.Norm();
            GeoVector y = z ^ x;
            AssertHit(new ConicalSurface(GeoPoint.Origin, x, y, z, Math.PI / 4), new BoundingBox(-30, 30, -30, 30, 10, 10.4));
        }

        [TestMethod]
        public void ConeNoHit()
        {
            ConicalSurface cone = new ConicalSurface(GeoPoint.Origin, GeoVector.XAxis, GeoVector.YAxis, GeoVector.ZAxis, Math.PI / 4);
            Assert.IsFalse(cone.HitTest(new BoundingBox(-1, 1, -1, 1, 5, 6), out _), "inside the upper half");
            Assert.IsFalse(cone.HitTest(new BoundingBox(-1, 1, -1, 1, -6, -5), out _), "inside the lower half");
            Assert.IsFalse(cone.HitTest(new BoundingBox(10, 11, -1, 1, -1, 1), out _), "outside");
        }

        /// <summary>
        /// Random boxes against randomly placed spheres, tori and cones, compared with a sampling of the whole box: when samples
        /// are found on both sides of the surface, HitTest must say so, and every returned point must be valid.
        /// </summary>
        [DataTestMethod]
        [DataRow("sphere")]
        [DataRow("torus")]
        [DataRow("cone")]
        public void RandomBoxesAgreeWithSampling(string kind)
        {
            Random random = new Random(4711);
            int hits = 0;
            for (int n = 0; n < 1500; n++)
            {
                GeoVector z = new GeoVector(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
                z.Norm();
                GeoVector x = z ^ GeoVector.XAxis;
                if (x.Length < 0.1) x = z ^ GeoVector.YAxis;
                x.Norm();
                GeoVector y = z ^ x;
                GeoPoint c = new GeoPoint(random.NextDouble() * 4 - 2, random.NextDouble() * 4 - 2, random.NextDouble() * 4 - 2);
                ISurface surface;
                switch (kind)
                {
                    case "sphere":
                        double r = 2 + 8 * random.NextDouble();
                        surface = new SphericalSurface(c, r * x, r * y, r * z);
                        break;
                    case "torus":
                        double major = 4 + 6 * random.NextDouble();
                        surface = new ToroidalSurface(c, x, y, z, major, major * (0.1 + 0.8 * random.NextDouble()));
                        break;
                    default:
                        surface = new ConicalSurface(c, x, y, z, 0.2 + random.NextDouble());
                        break;
                }
                double x0 = -15 + 30 * random.NextDouble(), y0 = -15 + 30 * random.NextDouble(), z0 = -15 + 30 * random.NextDouble();
                double size = Math.Pow(2, random.Next(-3, 4));
                BoundingBox box = new BoundingBox(x0, x0 + size * (0.2 + random.NextDouble()), y0, y0 + size * (0.2 + random.NextDouble()),
                    z0, z0 + size * (0.2 + random.NextDouble()));

                bool negative = false, positive = false;
                const int m = 10;
                for (int i = 0; i <= m; i++)
                    for (int j = 0; j <= m; j++)
                        for (int k = 0; k <= m; k++)
                        {
                            GeoPoint p = new GeoPoint(box.Xmin + i * (box.Xmax - box.Xmin) / m, box.Ymin + j * (box.Ymax - box.Ymin) / m,
                                box.Zmin + k * (box.Zmax - box.Zmin) / m);
                            if (surface.Orientation(p) < 0) negative = true; else positive = true;
                        }
                bool hit = surface.HitTest(box, out GeoPoint2D uv);
                if (negative && positive) Assert.IsTrue(hit, $"case {n}: the {kind} passes through the box, but HitTest says no");
                if (hit)
                {
                    AssertValidPoint(surface, box, uv, $"case {n}: ");
                    ++hits;
                }
            }
            Assert.IsTrue(hits > 50, $"only {hits} hits, the random boxes don't test much");
        }
    }
}
