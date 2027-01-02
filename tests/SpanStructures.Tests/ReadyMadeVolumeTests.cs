using System;
using System.Collections.Generic;
using System.Linq;
using FluentAssertions;
using SpanStructures;
using Xunit;
using ShapeOps = SpanStructures.ShapeOps<SpanStructures.Shape, SpanStructures.ShapeLayout>;

namespace SpanStructures.Tests
{
    /// <summary>
    /// <see cref="FrustumVolume"/>, <see cref="ObbVolume"/> and <see cref="ConeVolume"/>: on trees of every shape and
    /// primitive type, against the rules of <see cref="IVolumeQuery{T}"/>, and against oracles that find the least
    /// distance or depth of a primitive by search instead of by formula.
    /// </summary>
    public class ReadyMadeVolumeTests
    {
        private const double Side = 6e5;
        /// <summary>The oracles decide nothing closer to touching than this.</summary>
        private const double Tolerance = 1;

        /// <summary>A scalar field: a signed distance, or a depth that is negative strictly inside a volume.</summary>
        private delegate double Field(double x, double y, double z);

        // ---- volumes with their oracles ----

        private sealed class Case<TQ>
        {
            public TQ Volume;
            /// <summary>Negative strictly inside, convex, and changes by at most the distance moved.</summary>
            public Field Depth;
            /// <summary>Signed distance to the surface; null where the volume has no exact tests.</summary>
            public Field Distance;
        }

        private static void Unit(ref double x, ref double y, ref double z)
        {
            double l = Math.Sqrt(x * x + y * y + z * z);
            x /= l; y /= l; z /= l;
        }

        private static (double, double, double) Rotate(double qx, double qy, double qz, double qw, double x, double y, double z)
        {
            // v + 2 w (q x v) + 2 q x (q x v)
            double cx = qy * z - qz * y, cy = qz * x - qx * z, cz = qx * y - qy * x;
            double dx = qy * cz - qz * cy, dy = qz * cx - qx * cz, dz = qx * cy - qy * cx;
            return (x + 2 * (qw * cx + dx), y + 2 * (qw * cy + dy), z + 2 * (qw * cz + dz));
        }

        private static Case<ObbVolume> Obb(double cx, double cy, double cz, double qx, double qy, double qz, double qw, double hx, double hy, double hz)
        {
            double l = Math.Sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
            qx /= l; qy /= l; qz /= l; qw /= l;
            var u = Rotate(qx, qy, qz, qw, 1, 0, 0);
            var v = Rotate(qx, qy, qz, qw, 0, 1, 0);
            var w = Rotate(qx, qy, qz, qw, 0, 0, 1);
            (double, double, double) Gaps(double x, double y, double z)
            {
                double dx = x - cx, dy = y - cy, dz = z - cz;
                return (Math.Abs(dx * u.Item1 + dy * u.Item2 + dz * u.Item3) - hx,
                        Math.Abs(dx * v.Item1 + dy * v.Item2 + dz * v.Item3) - hy,
                        Math.Abs(dx * w.Item1 + dy * w.Item2 + dz * w.Item3) - hz);
            }
            double Depth(double x, double y, double z)
            {
                var g = Gaps(x, y, z);
                return Math.Max(g.Item1, Math.Max(g.Item2, g.Item3));
            }
            double Distance(double x, double y, double z)
            {
                var g = Gaps(x, y, z);
                double inner = Math.Max(g.Item1, Math.Max(g.Item2, g.Item3));
                if (inner <= 0) return inner;
                double ox = Math.Max(g.Item1, 0), oy = Math.Max(g.Item2, 0), oz = Math.Max(g.Item3, 0);
                return Math.Sqrt(ox * ox + oy * oy + oz * oz);
            }
            return new Case<ObbVolume> { Volume = ObbVolume.FromRotation(cx, cy, cz, qx, qy, qz, qw, hx, hy, hz), Depth = Depth, Distance = Distance };
        }

        private static double PointSegment(double px, double py, double ax, double ay, double bx, double by)
        {
            double ex = bx - ax, ey = by - ay;
            double t = Math.Clamp(((px - ax) * ex + (py - ay) * ey) / (ex * ex + ey * ey), 0, 1);
            double dx = ax + t * ex - px, dy = ay + t * ey - py;
            return Math.Sqrt(dx * dx + dy * dy);
        }

        private static Case<ConeVolume> Cone(double px, double py, double pz, double dx, double dy, double dz, double h, double angle)
        {
            var volume = new ConeVolume(px, py, pz, dx, dy, dz, h, angle);
            Unit(ref dx, ref dy, ref dz);
            double radius = h * Math.Tan(angle);
            (double, double) HalfPlane(double x, double y, double z)
            {
                double vx = x - px, vy = y - py, vz = z - pz;
                double a = vx * dx + vy * dy + vz * dz;
                return (a, Math.Sqrt(Math.Max(0, vx * vx + vy * vy + vz * vz - a * a)));
            }
            double Depth(double x, double y, double z)
            {
                var p = HalfPlane(x, y, z);
                return Math.Max(p.Item2 * Math.Cos(angle) - p.Item1 * Math.Sin(angle), p.Item1 - h);
            }
            // the cone is a triangle in the half plane of the axis and the point: distance to its side and its base
            double Distance(double x, double y, double z)
            {
                var p = HalfPlane(x, y, z);
                double d = Math.Min(PointSegment(p.Item1, p.Item2, 0, 0, h, radius), PointSegment(p.Item1, p.Item2, h, -radius, h, radius));
                return Depth(x, y, z) < 0 ? -d : d;
            }
            return new Case<ConeVolume> { Volume = volume, Depth = Depth, Distance = Distance };
        }

        private static Case<FrustumVolume> Frustum(Random rng)
        {
            double ex = (rng.NextDouble() - 0.5) * Side, ey = (rng.NextDouble() - 0.5) * Side, ez = (rng.NextDouble() - 0.5) * Side;
            var volume = FrustumVolume.Perspective(ex, ey, ez, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5,
                rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5,
                fovY: 0.4 + rng.NextDouble() * 0.9, aspect: 1 + rng.NextDouble(), near: 1e3 + rng.NextDouble() * 2e4, far: 1e5 + rng.NextDouble() * 4e5);
            double Depth(double x, double y, double z) =>
                -Math.Min(Math.Min(volume.Left.Distance(x, y, z), volume.Right.Distance(x, y, z)),
                    Math.Min(Math.Min(volume.Bottom.Distance(x, y, z), volume.Top.Distance(x, y, z)),
                        Math.Min(volume.Near.Distance(x, y, z), volume.Far.Distance(x, y, z))));
            return new Case<FrustumVolume> { Volume = volume, Depth = Depth };
        }

        private static Case<FrustumVolume>[] RandomFrusta(int count, int seed)
        {
            var rng = new Random(seed);
            return Enumerable.Range(0, count).Select(_ => Frustum(rng)).ToArray();
        }

        /// <summary>Every fourth box has the axes of the world, and every fourth a quarter turn, where edges are parallel to them.</summary>
        private static Case<ObbVolume>[] RandomObbs(int count, int seed)
        {
            var rng = new Random(seed);
            var cases = new Case<ObbVolume>[count];
            for (int i = 0; i < count; i++)
            {
                double x = (rng.NextDouble() - 0.5) * Side, y = (rng.NextDouble() - 0.5) * Side, z = (rng.NextDouble() - 0.5) * Side;
                double qx = rng.NextDouble() - 0.5, qy = rng.NextDouble() - 0.5, qz = rng.NextDouble() - 0.5, qw = rng.NextDouble() - 0.5;
                if (i % 4 == 1) { qx = qy = qz = 0; qw = 1; }
                if (i % 4 == 3) { qx = qy = 0; qz = qw = 1; }
                cases[i] = Obb(x, y, z, qx, qy, qz, qw, 2e4 + rng.NextDouble() * 1.5e5, 2e4 + rng.NextDouble() * 1.5e5, 2e4 + rng.NextDouble() * 1.5e5);
            }
            return cases;
        }

        /// <summary>Every fourth cone points along an axis of the world.</summary>
        private static Case<ConeVolume>[] RandomCones(int count, int seed)
        {
            var rng = new Random(seed);
            var cases = new Case<ConeVolume>[count];
            for (int i = 0; i < count; i++)
            {
                double x = (rng.NextDouble() - 0.5) * Side, y = (rng.NextDouble() - 0.5) * Side, z = (rng.NextDouble() - 0.5) * Side;
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5;
                if (i % 4 == 1) { dx = 0; dy = i % 8 == 1 ? 1 : -1; dz = 0; }
                cases[i] = Cone(x, y, z, dx, dy, dz, 1e5 + rng.NextDouble() * 4e5, 0.15 + rng.NextDouble() * 1.1);
            }
            return cases;
        }

        // ---- scenes ----

        private static Sphere4[] Spheres(int n, int seed) => BvhTestData.RandomSpheres(n, seed, Side, minR: -8000, maxR: 30_000);
        private static Aabb[] Boxes(int n, int seed) => AabbTests.RandomBoxes(n, seed, Side);
        private static Capsule[] Capsules(int n, int seed) => CapsuleTests.RandomCapsules(n, seed, Side);
        private static Triangle[] Triangles(int n, int seed) => TriangleTests.RandomTriangles(n, seed, Side);
        private static Obb[] TurnedBoxes(int n, int seed) => ObbTests.RandomObbs(n, seed, Side);
        private static Shape[] Shapes(int n, int seed) => ShapeTests.RandomShapes(n, seed, Side);

        // ---- oracles ----

        /// <summary>Least value of a convex function on [0, 1], by golden section search.</summary>
        private static double Least(Func<double, double> f, int steps)
        {
            const double k = 0.6180339887498949;
            double lo = 0, hi = 1, t1 = 1 - k, t2 = k, f1 = f(t1), f2 = f(t2);
            double best = Math.Min(Math.Min(f(0), f(1)), Math.Min(f1, f2));
            for (int i = 0; i < steps; i++)
            {
                if (f1 < f2) { hi = t2; t2 = t1; f2 = f1; t1 = hi - k * (hi - lo); f1 = f(t1); best = Math.Min(best, f1); }
                else { lo = t1; t1 = t2; f1 = f2; t2 = lo + k * (hi - lo); f2 = f(t2); best = Math.Min(best, f2); }
            }
            return best;
        }

        /// <summary>True or false where the least value is clear of the limit, else null.</summary>
        private static bool? Below(double least, double limit) =>
            least < limit - Tolerance ? true : least > limit + Tolerance ? false : (bool?)null;

        private static bool? Expected(Field distance, in Sphere4 s) => Below(distance(s.X, s.Y, s.Z), s.R);

        private static bool? Expected(Field distance, Capsule c)
        {
            double ex = c.BX - c.AX, ey = c.BY - c.AY, ez = c.BZ - c.AZ;
            double middle = distance(c.AX + 0.5 * ex, c.AY + 0.5 * ey, c.AZ + 0.5 * ez), half = 0.5 * Math.Sqrt(ex * ex + ey * ey + ez * ez);
            if (middle < c.R - Tolerance) return true;
            if (middle - half > c.R + Tolerance) return false;
            return Below(Least(t => distance(c.AX + t * ex, c.AY + t * ey, c.AZ + t * ez), 70), c.R);
        }

        /// <summary>
        /// The vertices are on a line, and only rounding gives the triangle a normal. Whether it is valid then depends
        /// on the frame it is tested in.
        /// </summary>
        private static bool IsSliver(Triangle t)
        {
            double abx = t.BX - t.AX, aby = t.BY - t.AY, abz = t.BZ - t.AZ, acx = t.CX - t.AX, acy = t.CY - t.AY, acz = t.CZ - t.AZ;
            double nx = aby * acz - abz * acy, ny = abz * acx - abx * acz, nz = abx * acy - aby * acx;
            return nx * nx + ny * ny + nz * nz < 1e-20 * (abx * abx + aby * aby + abz * abz) * (acx * acx + acy * acy + acz * acz);
        }

        private static bool? Expected(Field depth, Triangle t)
        {
            if (!t.IsValid) return false;
            if (IsSliver(t)) return null;
            double mx = (t.AX + t.BX + t.CX) / 3, my = (t.AY + t.BY + t.CY) / 3, mz = (t.AZ + t.BZ + t.CZ) / 3;
            double reach = new[] { (t.AX, t.AY, t.AZ), (t.BX, t.BY, t.BZ), (t.CX, t.CY, t.CZ) }
                .Max(p => Math.Sqrt((p.Item1 - mx) * (p.Item1 - mx) + (p.Item2 - my) * (p.Item2 - my) + (p.Item3 - mz) * (p.Item3 - mz)));
            double middle = depth(mx, my, mz);
            if (middle < -Tolerance) return true;
            if (middle - reach > Tolerance) return false;
            double least = Least(u => Least(v =>
            {
                double b = u, c = (1 - u) * v, a = 1 - b - c;
                return depth(a * t.AX + b * t.BX + c * t.CX, a * t.AY + b * t.BY + c * t.CY, a * t.AZ + b * t.BZ + c * t.CZ);
            }, 40), 40);
            return Below(least, 0);
        }

        private static bool? Expected(Field depth, Aabb b)
        {
            if (!b.IsValid) return false;
            double ex = b.MaxX - b.MinX, ey = b.MaxY - b.MinY, ez = b.MaxZ - b.MinZ;
            double middle = depth(b.MinX + 0.5 * ex, b.MinY + 0.5 * ey, b.MinZ + 0.5 * ez), reach = 0.5 * Math.Sqrt(ex * ex + ey * ey + ez * ez);
            if (middle < -Tolerance) return true;
            if (middle - reach > Tolerance) return false;
            double least = Least(u => Least(v => Least(w => depth(b.MinX + u * ex, b.MinY + v * ey, b.MinZ + w * ez), 30), 30), 30);
            return Below(least, 0);
        }

        private static bool? Expected(Field depth, Obb b)
        {
            b.AxisW(out double wx, out double wy, out double wz);
            double At(double u, double v, double w) => depth(b.X + u * b.UX + v * b.VX + w * wx, b.Y + u * b.UY + v * b.VY + w * wy, b.Z + u * b.UZ + v * b.VZ + w * wz);
            double middle = At(0, 0, 0), reach = Math.Sqrt(b.HU * b.HU + b.HV * b.HV + b.HW * b.HW);
            if (middle < -Tolerance) return true;
            if (middle - reach > Tolerance) return false;
            return Below(Least(u => Least(v => Least(w => At((2 * u - 1) * b.HU, (2 * v - 1) * b.HV, (2 * w - 1) * b.HW), 30), 30), 30), 0);
        }

        /// <summary>Compares the exact tests with the oracles and returns how many pairs the oracle called overlapping, apart and too close to call.</summary>
        private static (int, int, int) Compare<T>(T[] items, int volumes, Func<int, T, bool> actual, Func<int, T, bool?> expected)
        {
            int overlapping = 0, apart = 0, close = 0;
            var wrong = new List<string>();
            for (int q = 0; q < volumes; q++)
                for (int i = 0; i < items.Length; i++)
                {
                    bool? e = expected(q, items[i]);
                    if (e == null) { close++; continue; }
                    if (e.Value) overlapping++; else apart++;
                    if (actual(q, items[i]) != e.Value) wrong.Add($"volume {q}, {typeof(T).Name} {i}: expected {e.Value}");
                }
            wrong.Should().BeEmpty();
            return (overlapping, apart, close);
        }

        private static void AssertWellSpread((int, int, int) counts)
        {
            counts.Item1.Should().BeGreaterThan(100, "many pairs should overlap");
            counts.Item2.Should().BeGreaterThan(100, "many pairs should be apart");
            counts.Item3.Should().BeLessThan((counts.Item1 + counts.Item2) / 20, "few pairs should be too close to call");
        }

        // ---- trees ----

        /// <summary>Each volume on flat trees of three leaf sizes and a dynamic tree, over every primitive type.</summary>
        private static void AssertSameOnEveryTree<TQ>(TQ[] volumes, int seed)
            where TQ : struct, IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>, IVolumeQuery<Obb>, IVolumeQuery<Shape>
        {
            const int n = 1500;
            VolumeQueryTests.AssertSelective(VolumeQueryTests.AssertMatchesBruteForce<Sphere4, SphereOps, TQ>(Spheres(n, seed), volumes), n);
            VolumeQueryTests.AssertSelective(VolumeQueryTests.AssertMatchesBruteForce<Aabb, AabbOps, TQ>(Boxes(n, seed + 1), volumes), n);
            VolumeQueryTests.AssertSelective(VolumeQueryTests.AssertMatchesBruteForce<Capsule, CapsuleOps, TQ>(Capsules(n, seed + 2), volumes), n);
            VolumeQueryTests.AssertSelective(VolumeQueryTests.AssertMatchesBruteForce<Triangle, TriangleOps, TQ>(Triangles(n, seed + 3), volumes), n);
            VolumeQueryTests.AssertSelective(VolumeQueryTests.AssertMatchesBruteForce<Shape, ShapeOps, TQ>(Shapes(n, seed + 4), volumes), n);
            VolumeQueryTests.AssertSelective(VolumeQueryTests.AssertMatchesBruteForce<Obb, ObbOps, TQ>(TurnedBoxes(n, seed + 5), volumes), n);
        }

        [Fact]
        public void Frustum_MatchesBruteForceOnEveryTree() =>
            AssertSameOnEveryTree(RandomFrusta(40, 201).Select(c => c.Volume).ToArray(), 202);

        [Fact]
        public void Obb_MatchesBruteForceOnEveryTree() =>
            AssertSameOnEveryTree(RandomObbs(40, 211).Select(c => c.Volume).ToArray(), 212);

        [Fact]
        public void Cone_MatchesBruteForceOnEveryTree() =>
            AssertSameOnEveryTree(RandomCones(40, 221).Select(c => c.Volume).ToArray(), 222);

        // ---- rules of IVolumeQuery ----

        /// <summary>
        /// The node test accepts the bounds and the fat bounds of whatever the exact test accepts, a box that contains
        /// an accepted box, and a box that covers everything.
        /// </summary>
        private static void AssertFollowsTheRules<TQ>(TQ[] volumes, int seed) where TQ : struct, IVolumeQuery<Shape>
        {
            var shapes = Shapes(1200, seed);
            var rng = new Random(seed + 1);
            var ops = new ShapeOps();
            double inf = double.PositiveInfinity;
            var everything = new Box3 { MinX = -inf, MinY = -inf, MinZ = -inf, MaxX = inf, MaxY = inf, MaxZ = inf };
            int accepted = 0, nested = 0;
            foreach (TQ v in volumes)
            {
                TQ volume = v;
                volume.MayOverlap(everything).Should().BeTrue("a box that covers everything holds every item");
                foreach (Shape shape in shapes)
                {
                    if (!volume.Overlaps(shape)) continue;
                    accepted++;
                    volume.MayOverlap(ops.Bounds(shape)).Should().BeTrue();
                    volume.MayOverlap(ops.FatBounds(shape, 0, 0)).Should().BeTrue();
                    volume.MayOverlap(ops.FatBounds(shape, 300, 0.2)).Should().BeTrue();
                }
                for (int i = 0; i < 2000; i++)
                {
                    double x = (rng.NextDouble() - 0.5) * 1.5 * Side, y = (rng.NextDouble() - 0.5) * 1.5 * Side, z = (rng.NextDouble() - 0.5) * 1.5 * Side;
                    double h = rng.NextDouble() < 0.3 ? 0 : rng.NextDouble() * 1e5;
                    var box = new Box3 { MinX = x - h, MinY = y - h, MinZ = z - h, MaxX = x + h, MaxY = y + h, MaxZ = z + h };
                    if (!volume.MayOverlap(box)) continue;
                    nested++;
                    // grown by nothing, by a little, by a lot, and without bound on some sides
                    for (int k = 0; k < 4; k++)
                    {
                        Box3 outer = box;
                        double g = k == 0 ? 0 : k == 1 ? rng.NextDouble() * 1e-6 : rng.NextDouble() * 1e5;
                        if (rng.Next(2) == 0) outer.MinX -= g;
                        if (rng.Next(2) == 0) outer.MinY -= g;
                        if (rng.Next(2) == 0) outer.MinZ -= g;
                        if (rng.Next(2) == 0) outer.MaxX += g;
                        if (rng.Next(2) == 0) outer.MaxY += g;
                        if (rng.Next(2) == 0) outer.MaxZ += g;
                        if (k == 3)
                        {
                            if (rng.Next(2) == 0) outer.MinX = -inf;
                            if (rng.Next(2) == 0) outer.MaxY = inf;
                            if (rng.Next(2) == 0) outer.MinZ = -inf;
                        }
                        volume.MayOverlap(outer).Should().BeTrue("a box that contains an accepted box is accepted");
                    }
                }
            }
            accepted.Should().BeGreaterThan(500);
            nested.Should().BeGreaterThan(500);
        }

        [Fact]
        public void Frustum_FollowsTheRulesOfVolumes() => AssertFollowsTheRules(RandomFrusta(30, 231).Select(c => c.Volume).ToArray(), 232);

        [Fact]
        public void Obb_FollowsTheRulesOfVolumes() => AssertFollowsTheRules(RandomObbs(30, 233).Select(c => c.Volume).ToArray(), 234);

        [Fact]
        public void Cone_FollowsTheRulesOfVolumes() => AssertFollowsTheRules(RandomCones(30, 235).Select(c => c.Volume).ToArray(), 236);

        /// <summary>A shape gets the answer of the primitive it holds.</summary>
        private static void AssertShapeFollowsItsPrimitive<TQ>(TQ[] volumes, int seed)
            where TQ : struct, IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>, IVolumeQuery<Capsule>, IVolumeQuery<Triangle>, IVolumeQuery<Obb>, IVolumeQuery<Shape>,
            IVolumeQuery<Shape56>, IVolumeQuery<Shape72>, IVolumeQuery<Shape80>
        {
            var shapes = Shapes(800, seed);
            foreach (TQ volume in volumes)
                foreach (Shape s in shapes)
                {
                    bool expected = s.Type == ShapeType.Sphere ? volume.Overlaps(s.Sphere) : s.Type == ShapeType.Aabb ? volume.Overlaps(s.Aabb)
                        : s.Type == ShapeType.Capsule ? volume.Overlaps(s.Capsule) : s.Type == ShapeType.Triangle ? volume.Overlaps(s.Triangle) : volume.Overlaps(s.Obb);
                    volume.Overlaps(s).Should().Be(expected);
                    // the smaller shapes get the same answer, and none for a type they have no room for
                    volume.Overlaps(SmallShapeTests.To56(s)).Should().Be(expected && s.Type <= ShapeType.Aabb);
                    volume.Overlaps(SmallShapeTests.To72(s)).Should().Be(expected && s.Type <= ShapeType.Capsule);
                    volume.Overlaps(SmallShapeTests.To80(s)).Should().Be(expected && s.Type <= ShapeType.Triangle);
                }
        }

        [Fact]
        public void Shape_GetsTheAnswerOfThePrimitiveItHolds()
        {
            AssertShapeFollowsItsPrimitive(RandomFrusta(10, 241).Select(c => c.Volume).ToArray(), 242);
            AssertShapeFollowsItsPrimitive(RandomObbs(10, 243).Select(c => c.Volume).ToArray(), 244);
            AssertShapeFollowsItsPrimitive(RandomCones(10, 245).Select(c => c.Volume).ToArray(), 246);
        }

        // ---- invalid items and volumes ----

        private static readonly Shape[] Unmatchable =
        {
            default, new Shape(new Sphere4(0, 0, 0, 1e9)) { Type = (ShapeType)99 },
            new Sphere4(double.NaN, 0, 0, 1e9), new Sphere4(0, 0, 0, double.NaN), new Sphere4(double.PositiveInfinity, 0, 0, 1),
            new Aabb(1, 0, 0, -1, 1, 1), new Aabb(double.NaN, -1, -1, 1, 1, 1), new Aabb(-1, -1, -1, 1, 1, double.NaN),
            new Capsule(0, double.NaN, 0, 1, 1, 1, 10), new Capsule(0, 0, 0, 1, 1, 1, double.NaN), new Capsule(0, 0, 0, double.PositiveInfinity, 0, 0, 10),
            new Triangle(0, 0, double.NaN, 1, 0, 0, 0, 1, 0), new Triangle(0, 0, 0, 1, 1, 1, 2, 2, 2), new Triangle(0, 0, 0, 0, 0, 0, 0, 1, 0),
            new Obb(0, 0, 0, 1, 1, 0, 0, 1, 1, 10, -1, 10), new Obb(0, double.NaN, 0, 1, 0, 0, 0, 1, 0, 1, 1, 1), new Obb(0, 0, 0, 1, 0, 0, 2, 0, 0, 1, 1, 1),
            new Obb(0, 0, 0, 1, 0, 0, 0, 1, 0, 1, double.PositiveInfinity, 1),
        };

        private static readonly Shape[] Matchable =
        {
            new Sphere4(0, 0, 0, 1), new Sphere4(0, 0, 0, double.PositiveInfinity), new Sphere4(1, 2, 3, -1),
            new Aabb(-1, -1, -1, 1, 1, 1), new Aabb(-1, 0, -1, 1, 0, 1), new Aabb(2, 2, 2, 2, 2, 2),
            new Capsule(0, 0, 0, 1, 1, 1, 10), new Capsule(0, 0, 0, 1, 1, 1, 0), new Capsule(3, 3, 3, 3, 3, 3, -1),
            new Triangle(0, 0, 0, 1, 0, 0, 0, 1, 0),
            new Obb(0, 0, 0, 1, 1, 0, 0, 1, 1, 1, 2, 3), new Obb(1, 1, 1, 1, 2, 3, 0, 1, 1, 1, 0, 1), new Obb(2, 2, 2, 1, 0, 0, 0, 1, 0, 0, 0, 0),
        };

        private static int Count<TQ>(TQ volume, Shape[] shapes) where TQ : struct, IVolumeQuery<Shape>
        {
            var bvh = new FlatPrimitiveBvh<Shape, ShapeOps>();
            bvh.Build(shapes);
            var count = new CountVisitor();
            bvh.Query(ref volume, ref count);
            return count.Count;
        }

        private static readonly Shape[] Mixed = Matchable.Concat(Unmatchable).ToArray();

        [Fact]
        public void VolumesAroundTheScene_ReportEveryValidItem_AndNoInvalidOne()
        {
            // Arrange
            var frustum = new FrustumVolume(new HalfSpace(1, 0, 0, 100), new HalfSpace(-1, 0, 0, 100), new HalfSpace(0, 1, 0, 100),
                new HalfSpace(0, -1, 0, 100), new HalfSpace(0, 0, 1, 100), new HalfSpace(0, 0, -1, 100));
            var obb = ObbVolume.FromRotation(0, 0, 0, 0.1, 0.2, 0.3, 0.9, 100, 100, 100);
            var cone = new ConeVolume(-200, -150, -100, 2, 1.5, 1, 1000, 0.8);

            // Act + Assert
            Count(frustum, Mixed).Should().Be(Matchable.Length);
            Count(obb, Mixed).Should().Be(Matchable.Length);
            Count(cone, Mixed).Should().Be(Matchable.Length);
            foreach (Shape s in Unmatchable)
                (frustum.Overlaps(s) || obb.Overlaps(s) || cone.Overlaps(s)).Should().BeFalse();
        }

        [Fact]
        public void InvalidVolumes_ReportNothing()
        {
            // Arrange
            double nan = double.NaN;
            var frustum = new FrustumVolume(new HalfSpace(1, 0, 0, 100), new HalfSpace(-1, 0, 0, 100), new HalfSpace(0, 1, 0, nan),
                new HalfSpace(0, -1, 0, 100), new HalfSpace(0, 0, 1, 100), new HalfSpace(0, 0, -1, 100));
            var obbs = new[]
            {
                new ObbVolume(0, 0, 0, 1, 0, 0, 0, 1, 0, 100, -1, 100), new ObbVolume(0, 0, 0, 1, 0, 0, 0, 1, 0, 100, nan, 100),
                new ObbVolume(nan, 0, 0, 1, 0, 0, 0, 1, 0, 100, 100, 100), new ObbVolume(0, 0, 0, 0, 0, 0, 0, 1, 0, 100, 100, 100),
                new ObbVolume(0, 0, 0, 1, 0, 0, 2, 0, 0, 100, 100, 100), ObbVolume.FromRotation(0, 0, 0, 0, 0, 0, 0, 100, 100, 100),
                ObbVolume.FromAabb(new Aabb(100, -100, -100, -100, 100, 100)), default,
                // turned, so that the bounds are valid although a half extent is negative
                new ObbVolume(0, 0, 0, 1, 1, 0, -1, 1, 0.5, 100, -1, 100), new ObbVolume(0, 0, 0, 1, 1, 0, -1, 1, 0.5, -1, 100, 100),
            };
            var cones = new[]
            {
                new ConeVolume(0, 0, -500, 0, 0, 1, 0, 0.8), new ConeVolume(0, 0, -500, 0, 0, 1, -1000, 0.8), new ConeVolume(0, 0, -500, 0, 0, 1, nan, 0.8),
                new ConeVolume(0, 0, -500, 0, 0, 1, double.PositiveInfinity, 0.8), new ConeVolume(0, 0, -500, 0, 0, 1, 1000, 0),
                new ConeVolume(0, 0, -500, 0, 0, 1, 1000, Math.PI / 2), new ConeVolume(0, 0, -500, 0, 0, 1, 1000, nan),
                new ConeVolume(0, 0, -500, 0, 0, 0, 1000, 0.8), new ConeVolume(nan, 0, -500, 0, 0, 1, 1000, 0.8), default,
            };

            // Act + Assert
            Count(frustum, Mixed).Should().Be(0);
            foreach (ObbVolume obb in obbs) Count(obb, Mixed).Should().Be(0);
            foreach (ConeVolume cone in cones) Count(cone, Mixed).Should().Be(0);
            Count(new ConeVolume(0, 0, -500, 0, 0, 1, 1000, 0.8), Mixed).Should().Be(Matchable.Length, "the same cone without a defect reports everything");
        }

        /// <summary>
        /// Boxes of the scene with one to three bounds moved to infinity, and all of space. Each gets the answer of
        /// the same box with a bound far outside the scene in place of the infinite one.
        /// </summary>
        private static void AssertUnboundedBoxes<TQ>(TQ[] volumes, int seed) where TQ : struct, IVolumeQuery<Aabb>, IVolumeQuery<Shape>
        {
            const double Far = 1e8;
            double inf = double.PositiveInfinity;
            var rng = new Random(seed);
            Aabb[] boxes = AabbTests.RandomBoxes(300, seed, Side, flats: false);
            int hits = 0, misses = 0;
            foreach (Aabb box in boxes)
            {
                var v = new[] { box.MinX, box.MinY, box.MinZ, box.MaxX, box.MaxY, box.MaxZ };
                var far = (double[])v.Clone();
                for (int k = 1 + rng.Next(3); k > 0; k--)
                {
                    int i = rng.Next(6);
                    v[i] = i < 3 ? -inf : inf;
                    far[i] = i < 3 ? -Far : Far;
                }
                var unbounded = new Aabb(v[0], v[1], v[2], v[3], v[4], v[5]);
                var bounded = new Aabb(far[0], far[1], far[2], far[3], far[4], far[5]);
                foreach (TQ volume in volumes)
                {
                    bool expected = volume.Overlaps(bounded);
                    volume.Overlaps(unbounded).Should().Be(expected);
                    volume.Overlaps((Shape)unbounded).Should().Be(expected);
                    if (expected) ((IVolumeQuery<Aabb>)volume).MayOverlap(unbounded.ToBox3()).Should().BeTrue("the node test accepts the bounds of what the exact test accepts");
                    if (expected) hits++; else misses++;
                }
            }
            hits.Should().BeGreaterThan(500);
            misses.Should().BeGreaterThan(500);
            var space = new Aabb(-inf, -inf, -inf, inf, inf, inf);
            foreach (TQ volume in volumes) volume.Overlaps(space).Should().BeTrue("all of space holds the volume");
        }

        [Fact]
        public void BoxWithInfiniteBounds_GetsTheAnswerOfTheSameBoxWithFarBounds()
        {
            AssertUnboundedBoxes(RandomFrusta(40, 261).Select(c => c.Volume).ToArray(), 262);
            AssertUnboundedBoxes(RandomObbs(40, 263).Select(c => c.Volume).ToArray(), 264);
            AssertUnboundedBoxes(RandomCones(40, 265).Select(c => c.Volume).ToArray(), 266);
        }

        [Fact]
        public void Frustum_BoxThatReachesItFromInfinity_IsReportedOncePastAPlane()
        {
            // Arrange: the cube of half extent 100 around the origin as six planes
            double inf = double.PositiveInfinity;
            var frustum = new FrustumVolume(new HalfSpace(1, 0, 0, 100), new HalfSpace(-1, 0, 0, 100), new HalfSpace(0, 1, 0, 100),
                new HalfSpace(0, -1, 0, 100), new HalfSpace(0, 0, 1, 100), new HalfSpace(0, 0, -1, 100));

            // Act + Assert
            frustum.Overlaps(new Aabb(-inf, -inf, 100, inf, inf, inf)).Should().BeFalse("touching is no overlap");
            frustum.Overlaps(new Aabb(-inf, -inf, 99.999, inf, inf, inf)).Should().BeTrue();
            frustum.Overlaps(new Aabb(-1, -1, -1, inf, 1, 1)).Should().BeTrue();
            frustum.Overlaps(new Aabb(101, -1, -1, inf, 1, 1)).Should().BeFalse();
            frustum.Overlaps(new Aabb(-inf, -inf, -inf, inf, inf, -inf)).Should().BeFalse("the box is at infinity");
        }

        [Fact]
        public void Query_ReportsBoxesWithInfiniteBounds()
        {
            // Arrange: a ground slab, a wall that ends at x = 0 and a beam along Y beside the frustum, among finite boxes
            double inf = double.PositiveInfinity;
            Aabb[] boxes = AabbTests.RandomBoxes(500, 271, Side);
            boxes[10] = new Aabb(-inf, -inf, -inf, inf, inf, -50);
            boxes[200] = new Aabb(-inf, -inf, -inf, 0, inf, inf);
            boxes[400] = new Aabb(500, -inf, 500, 600, inf, 600);
            var frustum = new FrustumVolume(new HalfSpace(1, 0, 0, 100), new HalfSpace(-1, 0, 0, 100), new HalfSpace(0, 1, 0, 100),
                new HalfSpace(0, -1, 0, 100), new HalfSpace(0, 0, 1, 100), new HalfSpace(0, 0, -1, 100));

            // Act + Assert
            frustum.Overlaps(boxes[10]).Should().BeTrue();
            frustum.Overlaps(boxes[200]).Should().BeTrue();
            frustum.Overlaps(boxes[400]).Should().BeFalse();
            VolumeQueryTests.AssertMatchesBruteForce<Aabb, AabbOps, FrustumVolume>(boxes, new[] { frustum });
        }

        [Fact]
        public void Obb_BoxThatReachesItFromInfinity_OverlapsOnlyPastTheFace()
        {
            // Arrange: the box around the origin with half extents 100, turned 45 degrees about Z; its corner is at x = 141.42
            double inf = double.PositiveInfinity;
            var obb = ObbVolume.FromRotation(0, 0, 0, 0, 0, Math.Sin(Math.PI / 8), Math.Cos(Math.PI / 8), 100, 100, 100);

            // Act + Assert
            obb.Overlaps(new Aabb(141, -1, -1, inf, 1, 1)).Should().BeTrue("the box goes past the corner");
            obb.Overlaps(new Aabb(142, -1, -1, inf, 1, 1)).Should().BeFalse("the box ends before the corner");
            obb.Overlaps(new Aabb(100, 60, -inf, inf, inf, inf)).Should().BeFalse("the corner of the box passes the edge on the outside");
            obb.Overlaps(new Aabb(100, 40, -inf, inf, inf, inf)).Should().BeTrue("the corner of the box is past the edge");
            obb.Overlaps(new Aabb(-inf, -inf, 100, inf, inf, inf)).Should().BeFalse("touching is no overlap");
            obb.Overlaps(new Aabb(-inf, -inf, 99.999, inf, inf, inf)).Should().BeTrue();
            obb.Overlaps(new Aabb(-inf, -inf, -inf, inf, inf, -inf)).Should().BeFalse("the box is at infinity");
            foreach (var flat in new[] { new Aabb(-1, 0, -1, 1, 0, 1), new Aabb(0, 0, 0, 0, 0, 0), new Aabb(7, 7, 7, 7, 7, 7) })
            {
                ObbVolume.FromAabb(flat).Overlaps(new Aabb(-inf, -5, -5, 9, 9, 9)).Should().BeTrue("a flat box that enters overlaps");
                ObbVolume.FromAabb(flat).Overlaps(new Aabb(-inf, -inf, -inf, inf, inf, inf)).Should().BeTrue();
                ObbVolume.FromAabb(flat).Overlaps(new Aabb(-inf, flat.MaxY, -5, 9, 9, 9)).Should().BeFalse("touching is no overlap");
            }
        }

        [Fact]
        public void Cone_BoxThatReachesItFromInfinity_OverlapsOnlyPastTheSurface()
        {
            // Arrange: apex at the origin, 100 up along Z, 45 degrees
            double inf = double.PositiveInfinity;
            var cone = new ConeVolume(0, 0, 0, 0, 0, 1, 100, Math.PI / 4);

            // Act + Assert
            cone.Overlaps(new Aabb(-inf, -inf, 100, inf, inf, inf)).Should().BeFalse("the box touches the base");
            cone.Overlaps(new Aabb(-inf, -inf, 99.999, inf, inf, inf)).Should().BeTrue();
            cone.Overlaps(new Aabb(-inf, -inf, -inf, inf, inf, 0)).Should().BeFalse("the box touches the apex");
            cone.Overlaps(new Aabb(-inf, -inf, -inf, inf, inf, 0.001)).Should().BeTrue();
            cone.Overlaps(new Aabb(50, -inf, -inf, inf, inf, 49)).Should().BeFalse("the edge of the box passes the side on the outside");
            cone.Overlaps(new Aabb(50, -inf, -inf, inf, inf, 51)).Should().BeTrue("the edge of the box is inside");
            cone.Overlaps(new Aabb(-1, -1, 40, 1, 1, inf)).Should().BeTrue("the box runs up the axis");
            cone.Overlaps(new Aabb(-inf, -inf, -inf, inf, inf, -inf)).Should().BeFalse("the box is at infinity");
        }

        // ---- frustum ----

        [Fact]
        public void Frustum_ReportsWhatIsNotOutsideAPlane()
        {
            // Arrange: the same planes in a volume written apart from the library
            var cases = RandomFrusta(30, 251);
            var reference = cases.Select(c => new PlaneCullingVolume
            {
                P0 = c.Volume.Left, P1 = c.Volume.Right, P2 = c.Volume.Bottom, P3 = c.Volume.Top, P4 = c.Volume.Near, P5 = c.Volume.Far,
            }).ToArray();

            // Act + Assert
            Compare(Spheres(500, 252), cases.Length, (q, s) => cases[q].Volume.Overlaps(s), (q, s) => reference[q].Overlaps(s)).Item1.Should().BeGreaterThan(100);
            Compare(Boxes(500, 253), cases.Length, (q, b) => cases[q].Volume.Overlaps(b), (q, b) => reference[q].Overlaps(b)).Item1.Should().BeGreaterThan(100);
            Compare(Capsules(500, 254), cases.Length, (q, c) => cases[q].Volume.Overlaps(c), (q, c) => reference[q].Overlaps(c)).Item1.Should().BeGreaterThan(100);
            Compare(Triangles(500, 255), cases.Length, (q, t) => cases[q].Volume.Overlaps(t), (q, t) => reference[q].Overlaps(t)).Item1.Should().BeGreaterThan(100);
            // for a box in any orientation: it has a corner inside every plane
            AssertWellSpread(Compare(TurnedBoxes(500, 259), cases.Length, (q, b) => cases[q].Volume.Overlaps(b), (q, b) => NotOutsideAPlane(cases[q].Volume, b)));
        }

        private static bool? NotOutsideAPlane(FrustumVolume f, Obb b)
        {
            b.AxisW(out double wx, out double wy, out double wz);
            double shallowest = double.PositiveInfinity;
            foreach (HalfSpace p in new[] { f.Left, f.Right, f.Bottom, f.Top, f.Near, f.Far })
            {
                double deepest = double.NegativeInfinity;
                for (int k = 0; k < 8; k++)
                {
                    double u = (k & 1) == 0 ? b.HU : -b.HU, v = (k & 2) == 0 ? b.HV : -b.HV, w = (k & 4) == 0 ? b.HW : -b.HW;
                    deepest = Math.Max(deepest, p.Distance(b.X + u * b.UX + v * b.VX + w * wx, b.Y + u * b.UY + v * b.VY + w * wy, b.Z + u * b.UZ + v * b.VZ + w * wz));
                }
                shallowest = Math.Min(shallowest, deepest);
            }
            return Below(-shallowest, 0);
        }

        [Fact]
        public void Frustum_ReportsEverythingThatEntersIt()
        {
            // Arrange
            var cases = RandomFrusta(30, 256);
            var boxes = Boxes(400, 257);
            var triangles = Triangles(400, 258);
            var turned = TurnedBoxes(400, 260);
            int entering = 0, extra = 0;

            // Act + Assert: the oracle finds the items with a point inside; the frustum may report more, but not much more
            for (int q = 0; q < cases.Length; q++)
            {
                foreach (Aabb b in boxes)
                {
                    bool? e = Expected(cases[q].Depth, b);
                    if (e == true) { entering++; cases[q].Volume.Overlaps(b).Should().BeTrue(); }
                    else if (e == false && cases[q].Volume.Overlaps(b)) extra++;
                }
                foreach (Obb b in turned)
                {
                    bool? e = Expected(cases[q].Depth, b);
                    if (e == true) { entering++; cases[q].Volume.Overlaps(b).Should().BeTrue(); }
                    else if (e == false && cases[q].Volume.Overlaps(b)) extra++;
                }
                foreach (Triangle t in triangles)
                {
                    bool? e = Expected(cases[q].Depth, t);
                    if (e == true) { entering++; cases[q].Volume.Overlaps(t).Should().BeTrue(); }
                    else if (e == false && cases[q].Volume.Overlaps(t)) extra++;
                }
            }
            entering.Should().BeGreaterThan(500);
            extra.Should().BeLessThan(entering / 20);
        }

        [Fact]
        public void Perspective_HasTheGivenEyeDirectionAndAngles()
        {
            // Arrange: looks along +Z with +Y up; 90 degrees high and twice as wide
            var frustum = FrustumVolume.Perspective(10, 20, 30, 0, 0, 5, 0, 3, 0, fovY: Math.PI / 2, aspect: 2, near: 1, far: 100);
            bool Inside(double x, double y, double z) => frustum.Overlaps(new Sphere4(10 + x, 20 + y, 30 + z, 1e-9));

            // Act + Assert
            Inside(0, 0, 50).Should().BeTrue();
            Inside(0, 0, 0.99).Should().BeFalse("it is nearer than near");
            Inside(0, 0, 1.01).Should().BeTrue();
            Inside(0, 0, 99.9).Should().BeTrue();
            Inside(0, 0, 100.1).Should().BeFalse("it is farther than far");
            Inside(0, 49.9, 50).Should().BeTrue();
            Inside(0, 50.1, 50).Should().BeFalse("it is above the top");
            Inside(0, -49.9, 50).Should().BeTrue();
            Inside(0, -50.1, 50).Should().BeFalse("it is below the bottom");
            Inside(99.9, 0, 50).Should().BeTrue();
            Inside(100.1, 0, 50).Should().BeFalse("it is beside the frustum");
            Inside(-99.9, 0, 50).Should().BeTrue();
            Inside(-100.1, 0, 50).Should().BeFalse("it is beside the frustum");
            Inside(0, 0, -50).Should().BeFalse("it is behind the eye");
            frustum.Near.Distance(10, 20, 31.5).Should().BeApproximately(0.5, 1e-12);
            frustum.Far.Distance(10, 20, 31.5).Should().BeApproximately(98.5, 1e-12);
        }

        [Fact]
        public void HalfSpace_Through_NormalizesAndFacesTheNormal()
        {
            // Arrange + Act
            var h = HalfSpace.Through(1, 2, 3, 0, 0, 10);
            var box = new Box3 { MinX = 0, MinY = 0, MinZ = -5, MaxX = 1, MaxY = 1, MaxZ = 4 };

            // Assert
            (h.NX, h.NY, h.NZ, h.D).Should().Be((0, 0, 1, -3));
            h.Distance(7, 8, 5).Should().Be(2);
            h.Distance(7, 8, 1).Should().Be(-2);
            h.Deepest(box).Should().Be(1);
            new HalfSpace(0, 0, -1, 3).Deepest(box).Should().Be(8);
        }

        // ---- box ----

        [Fact]
        public void Obb_MatchesTheOracles()
        {
            // Arrange
            var cases = RandomObbs(30, 261);

            // Act + Assert
            AssertWellSpread(Compare(Spheres(400, 262), cases.Length, (q, s) => cases[q].Volume.Overlaps(s), (q, s) => Expected(cases[q].Distance, s)));
            AssertWellSpread(Compare(Capsules(400, 263), cases.Length, (q, c) => cases[q].Volume.Overlaps(c), (q, c) => Expected(cases[q].Distance, c)));
            AssertWellSpread(Compare(Triangles(400, 264), cases.Length, (q, t) => cases[q].Volume.Overlaps(t), (q, t) => Expected(cases[q].Depth, t)));
            AssertWellSpread(Compare(Boxes(400, 265), cases.Length, (q, b) => cases[q].Volume.Overlaps(b), (q, b) => Expected(cases[q].Depth, b)));
            AssertWellSpread(Compare(TurnedBoxes(400, 266), cases.Length, (q, b) => cases[q].Volume.Overlaps(b), (q, b) => Expected(cases[q].Depth, b)));
        }

        [Fact]
        public void Obb_WithTheAxesOfTheWorld_MatchesTheAabbTests()
        {
            // Arrange
            var boxes = VolumeQueryTests.RandomBoxVolumes(40, 266);
            var obbs = boxes.Select(b => ObbVolume.FromAabb(b.Box)).ToArray();
            var along = boxes.Select(b => new ObbVolume(0.5 * (b.Box.MinX + b.Box.MaxX), 0.5 * (b.Box.MinY + b.Box.MaxY), 0.5 * (b.Box.MinZ + b.Box.MaxZ),
                3, 0, 0, 1, 2, 0, 0.5 * (b.Box.MaxX - b.Box.MinX), 0.5 * (b.Box.MaxY - b.Box.MinY), 0.5 * (b.Box.MaxZ - b.Box.MinZ))).ToArray();

            // Act + Assert
            foreach (var volumes in new[] { obbs, along })
            {
                Compare(BvhTestData.RandomSpheres(1500, 267, minR: -5000), 40, (q, s) => volumes[q].Overlaps(s), (q, s) => boxes[q].Overlaps(s)).Item1.Should().BeGreaterThan(100);
                Compare(AabbTests.RandomBoxes(1500, 268), 40, (q, b) => volumes[q].Overlaps(b), (q, b) => boxes[q].Overlaps(b)).Item1.Should().BeGreaterThan(100);
                Compare(CapsuleTests.RandomCapsules(1500, 269), 40, (q, c) => volumes[q].Overlaps(c), (q, c) => boxes[q].Overlaps(c)).Item1.Should().BeGreaterThan(100);
                Compare(TriangleTests.RandomTriangles(1500, 270), 40, (q, t) => volumes[q].Overlaps(t), (q, t) => IsSliver(t) && t.IsValid ? null : boxes[q].Overlaps(t)).Item1.Should().BeGreaterThan(100);
            }
            obbs[0].Bounds.MinX.Should().BeApproximately(boxes[0].Box.MinX, 1e-9);
            obbs[0].Bounds.MaxZ.Should().BeApproximately(boxes[0].Box.MaxZ, 1e-9);
        }

        [Fact]
        public void Obb_Touching_IsNoOverlap()
        {
            // Arrange: a cube of side 2, turned an eighth about Z, so an edge is at x = sqrt(2)
            double c = Math.Sqrt(0.5), edge = Math.Sqrt(2);
            var obb = new ObbVolume(0, 0, 0, c, c, 0, -c, c, 0, 1, 1, 1);
            var byQuaternion = ObbVolume.FromRotation(0, 0, 0, 0, 0, Math.Sin(Math.PI / 8), Math.Cos(Math.PI / 8), 1, 1, 1);

            foreach (ObbVolume v in new[] { obb, byQuaternion })
            {
                // Act + Assert
                v.Bounds.MaxX.Should().BeApproximately(edge, 1e-12);
                v.Overlaps(new Sphere4(edge + 1, 0, 0, 0.999)).Should().BeFalse();
                v.Overlaps(new Sphere4(edge + 1, 0, 0, 1.001)).Should().BeTrue();
                v.Overlaps(new Sphere4(0, 0, 0, -0.999)).Should().BeTrue("the center is 1 deep");
                v.Overlaps(new Sphere4(0, 0, 0, -1.001)).Should().BeFalse();
                v.Overlaps(new Aabb(edge + 0.001, -1, -1, edge + 1, 1, 1)).Should().BeFalse();
                v.Overlaps(new Aabb(edge - 0.001, -1, -1, edge + 1, 1, 1)).Should().BeTrue();
                // inside the bounds of the box, and outside the face x + y = sqrt(2)
                v.Overlaps(new Aabb(0.72, 0.72, -1, 1.4, 1.4, 1)).Should().BeFalse();
                v.Overlaps(new Aabb(0.70, 0.70, -1, 1.4, 1.4, 1)).Should().BeTrue();
                v.Overlaps(new Aabb(0.70, 0.70, 0.5, 1.4, 1.4, 0.5)).Should().BeTrue("a flat box that enters overlaps");
                v.Overlaps(new Aabb(0.70, 0.70, 1, 1.4, 1.4, 1)).Should().BeFalse("it lies in a face");
                v.Overlaps(new Capsule(edge + 1, -5, 0, edge + 1, 5, 0, 0.999)).Should().BeFalse();
                v.Overlaps(new Capsule(edge + 1, -5, 0, edge + 1, 5, 0, 1.001)).Should().BeTrue();
                v.Overlaps(new Triangle(edge + 0.001, -5, -5, edge + 0.001, 5, -5, edge + 0.001, 0, 5)).Should().BeFalse();
                v.Overlaps(new Triangle(edge - 0.001, -5, -5, edge - 0.001, 5, -5, edge - 0.001, 0, 5)).Should().BeTrue();
            }
        }

        [Fact]
        public void Obb_EdgesThatPassEachOther_AreSeparatedByTheirCrossProduct()
        {
            // Arrange: a cube turned so that one of its edges, along (1, 1, 0), passes the edge of the item along X.
            // Neither box has a face between the two, so only the cross product of the edges separates them.
            double c = Math.Sqrt(0.5);
            // axes: U = (c, c, 0), V = (-c, c, 0) turned an eighth about U
            var obb = new ObbVolume(0, 0, 0, c, c, 0, -c * c, c * c, c, 1, 1, 1);
            Field depth = (x, y, z) =>
            {
                double u = Math.Abs(x * c + y * c) - 1, v = Math.Abs(-x * c * c + y * c * c + z * c) - 1, w = Math.Abs(x * c * c - y * c * c + z * c) - 1;
                return Math.Max(u, Math.Max(v, w));
            };
            int overlapping = 0, apart = 0;

            // Act + Assert: boxes slid along the diagonal past the top edge of the volume
            for (int i = 0; i <= 400; i++)
            {
                double s = 0.6 + i * 0.002;
                var item = new Aabb(-3, s, s, 3, s + 1, s + 1);
                bool? expected = Below(Least(u => Least(v => Least(w => depth(item.MinX + 6 * u, item.MinY + v, item.MinZ + w), 40), 40), 40) * 1e6, 0);
                if (expected == null) continue;
                obb.Overlaps(item).Should().Be(expected.Value, $"at {s}");
                if (expected.Value) overlapping++; else apart++;
            }
            overlapping.Should().BeGreaterThan(20);
            apart.Should().BeGreaterThan(20);
        }

        // ---- cone ----

        [Fact]
        public void Cone_MatchesTheOracles()
        {
            // Arrange
            var cases = RandomCones(30, 271);

            // Act + Assert
            AssertWellSpread(Compare(Spheres(400, 272), cases.Length, (q, s) => cases[q].Volume.Overlaps(s), (q, s) => Expected(cases[q].Distance, s)));
            AssertWellSpread(Compare(Capsules(400, 273), cases.Length, (q, c) => cases[q].Volume.Overlaps(c), (q, c) => Expected(cases[q].Distance, c)));
            AssertWellSpread(Compare(Triangles(400, 274), cases.Length, (q, t) => cases[q].Volume.Overlaps(t), (q, t) => Expected(cases[q].Depth, t)));
            AssertWellSpread(Compare(Boxes(400, 275), cases.Length, (q, b) => cases[q].Volume.Overlaps(b), (q, b) => Expected(cases[q].Depth, b)));
            AssertWellSpread(Compare(TurnedBoxes(400, 276), cases.Length, (q, b) => cases[q].Volume.Overlaps(b), (q, b) => Expected(cases[q].Depth, b)));
        }

        [Fact]
        public void Cone_SignedDistance_MatchesTheDistanceInTheHalfPlane()
        {
            // Arrange
            var cases = RandomCones(40, 276);
            var rng = new Random(277);
            int inside = 0;

            // Act + Assert
            foreach (var c in cases)
                for (int i = 0; i < 2000; i++)
                {
                    double x = (rng.NextDouble() - 0.5) * 1.5 * Side, y = (rng.NextDouble() - 0.5) * 1.5 * Side, z = (rng.NextDouble() - 0.5) * 1.5 * Side;
                    double d = c.Volume.SignedDistance(x, y, z);
                    d.Should().BeApproximately(c.Distance(x, y, z), 1e-6);
                    if (d < 0) inside++;
                }
            inside.Should().BeGreaterThan(1000);
        }

        [Fact]
        public void Cone_Touching_IsNoOverlap()
        {
            // Arrange: apex at the origin, along +X, height 10, radius 10
            var cone = new ConeVolume(0, 0, 0, 5, 0, 0, 10, Math.PI / 4);
            double deep = 5 * Math.Sqrt(0.5);

            // Act + Assert: spheres at the apex, the base, the rim and the side
            cone.Bounds.MinX.Should().Be(0);
            cone.Bounds.MaxX.Should().Be(10);
            cone.Bounds.MinY.Should().BeApproximately(-10, 1e-12);
            cone.Bounds.MaxZ.Should().BeApproximately(10, 1e-12);
            cone.Overlaps(new Sphere4(-1, 0, 0, 0.999)).Should().BeFalse();
            cone.Overlaps(new Sphere4(-1, 0, 0, 1.001)).Should().BeTrue();
            cone.Overlaps(new Sphere4(11, 3, 0, 0.999)).Should().BeFalse();
            cone.Overlaps(new Sphere4(11, 3, 0, 1.001)).Should().BeTrue();
            cone.Overlaps(new Sphere4(13, 14, 0, 4.999)).Should().BeFalse();
            cone.Overlaps(new Sphere4(13, 14, 0, 5.001)).Should().BeTrue();
            cone.Overlaps(new Sphere4(4, 0, 6, Math.Sqrt(2) - 0.001)).Should().BeFalse();
            cone.Overlaps(new Sphere4(4, 0, 6, Math.Sqrt(2) + 0.001)).Should().BeTrue();
            cone.Overlaps(new Sphere4(5, 0, 0, 0)).Should().BeTrue("the center is inside");
            cone.Overlaps(new Sphere4(5, 0, 0, -deep + 0.001)).Should().BeTrue();
            cone.Overlaps(new Sphere4(5, 0, 0, -deep - 0.001)).Should().BeFalse();
            cone.Overlaps(new Sphere4(9, 0, 0, -0.999)).Should().BeTrue("the base is 1 away");
            cone.Overlaps(new Sphere4(9, 0, 0, -1.001)).Should().BeFalse();

            // capsules: beside the rim, through the cone, and along the base
            double rim = Math.Sqrt(125);
            cone.Overlaps(new Capsule(5, 20, -30, 5, 20, 30, rim - 0.001)).Should().BeFalse();
            cone.Overlaps(new Capsule(5, 20, -30, 5, 20, 30, rim + 0.001)).Should().BeTrue();
            cone.Overlaps(new Capsule(5, -50, 0, 5, 50, 0, 0)).Should().BeTrue("the segment goes through the cone");
            cone.Overlaps(new Capsule(5, -50, 0, 5, 50, 0, -deep + 0.001)).Should().BeTrue();
            cone.Overlaps(new Capsule(5, -50, 0, 5, 50, 0, -deep - 0.001)).Should().BeFalse();
            cone.Overlaps(new Capsule(10, -50, 0, 10, 50, 0, 0)).Should().BeFalse("the segment lies in the base");
            cone.Overlaps(new Capsule(-3, -50, 0, -3, 50, 0, 2.999)).Should().BeFalse();
            cone.Overlaps(new Capsule(-3, -50, 0, -3, 50, 0, 3.001)).Should().BeTrue();

            // triangles the cone goes through without reaching an edge, and in the plane of the base
            cone.Overlaps(new Triangle(5, -100, -100, 5, 100, -100, 5, 0, 100)).Should().BeTrue();
            cone.Overlaps(new Triangle(9.999, -100, -100, 9.999, 100, -100, 9.999, 0, 100)).Should().BeTrue();
            cone.Overlaps(new Triangle(10, -100, -100, 10, 100, -100, 10, 0, 100)).Should().BeFalse();
            cone.Overlaps(new Triangle(-0.001, -100, -100, -0.001, 100, -100, -0.001, 0, 100)).Should().BeFalse();
            cone.Overlaps(new Triangle(0.001, -100, -100, 0.001, 100, -100, 0.001, 0, 100)).Should().BeTrue();
            cone.Overlaps(new Triangle(-100, -100, 0, 100, -100, 0, 0, 100, 0)).Should().BeTrue("it holds the axis");
            cone.Overlaps(new Triangle(-100, -100, 7, 100, -100, 7, 0, 100, 7)).Should().BeTrue("it cuts the cone beside the axis");
            cone.Overlaps(new Triangle(-100, -100, 10.001, 100, -100, 10.001, 0, 100, 10.001)).Should().BeFalse();
            cone.Overlaps(new Triangle(4, 0.1, 0.1, 5, 0.1, -0.2, 6, -0.2, 0.1)).Should().BeTrue("it is inside");
            // a tilted plane beyond the side: x - y = -0.01 touches nothing, x - y = 0.01 cuts the cone
            cone.Overlaps(new Triangle(-50.01, -50, -100, 50, 50.01, -100, 0, 0.01, 100)).Should().BeFalse();
            cone.Overlaps(new Triangle(-49.99, -50, -100, 50, 49.99, -100, 0, -0.01, 100)).Should().BeTrue();

            // boxes: around the cone, inside it, through it, flat, and at the base
            cone.Overlaps(new Aabb(-100, -100, -100, 100, 100, 100)).Should().BeTrue();
            cone.Overlaps(new Aabb(7, 0.1, 0.1, 7.1, 0.2, 0.2)).Should().BeTrue();
            cone.Overlaps(new Aabb(7, -100, -100, 8, 100, 100)).Should().BeTrue("the cone goes through its faces");
            cone.Overlaps(new Aabb(7, -100, -100, 7, 100, 100)).Should().BeTrue("a flat box that enters overlaps");
            cone.Overlaps(new Aabb(7, 3, -100, 7, 3, 100)).Should().BeTrue("a segment that enters overlaps");
            cone.Overlaps(new Aabb(7, 3, 1, 7, 3, 1)).Should().BeTrue("a point inside overlaps");
            cone.Overlaps(new Aabb(10, -100, -100, 10, 100, 100)).Should().BeFalse("it lies in the base");
            cone.Overlaps(new Aabb(10, -1, -1, 12, 1, 1)).Should().BeFalse();
            cone.Overlaps(new Aabb(9.999, -1, -1, 12, 1, 1)).Should().BeTrue();
            cone.Overlaps(new Aabb(-2, -1, -1, 0, 1, 1)).Should().BeFalse("it touches the apex");
            cone.Overlaps(new Aabb(-2, -1, -1, 0.001, 1, 1)).Should().BeTrue();
            cone.Overlaps(new Aabb(2, 3.001, -1, 3, 9, 1)).Should().BeFalse("its edge is just outside the side");
            cone.Overlaps(new Aabb(2, 2.999, -1, 3, 9, 1)).Should().BeTrue();
            cone.Overlaps(new Aabb(8, 8, 8, 10, 10, 10)).Should().BeFalse("it is inside the bounds and outside the cone");
        }

        [Fact]
        public void Cone_TurnedBoxThatTouchesIt_IsNoOverlap()
        {
            // Arrange: large slabs under the base and against the side of cones in every direction
            var rng = new Random(282);
            int touching = 0, entering = 0;
            for (int i = 0; i < 3000; i++)
            {
                double far = i % 4 < 2 ? 1e4 : 1;
                double px = (rng.NextDouble() - 0.5) * far, py = (rng.NextDouble() - 0.5) * far, pz = (rng.NextDouble() - 0.5) * far;
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5;
                double ex = rng.NextDouble() - 0.5, ey = rng.NextDouble() - 0.5, ez = rng.NextDouble() - 0.5;
                Unit(ref dx, ref dy, ref dz);
                double along = dx * ex + dy * ey + dz * ez, angle = 0.1 + rng.NextDouble() * 1.2, height = 1 + rng.NextDouble() * 50;
                ex -= along * dx; ey -= along * dy; ez -= along * dz;
                Unit(ref ex, ref ey, ref ez);
                var cone = new ConeVolume(px, py, pz, dx, dy, dz, height, angle);
                double size = Math.Pow(10, rng.NextDouble() * 6), thick = 1 + rng.NextDouble() * 10;
                // the normal that points out of the cone, and a point where the slab touches it
                double c = Math.Cos(angle), s = Math.Sin(angle), k = i % 2 == 0 ? height : 0;
                double nx = i % 2 == 0 ? dx : c * ex - s * dx, ny = i % 2 == 0 ? dy : c * ey - s * dy, nz = i % 2 == 0 ? dz : c * ez - s * dz;
                // the cone is up to half the size of the slab away from its middle
                double fx = dy * ez - dz * ey, fy = dz * ex - dx * ez, fz = dx * ey - dy * ex, off = (rng.NextDouble() - 0.5) * size;
                Obb Slab(double gap) => new Obb(px + k * dx + (thick + gap) * nx + off * fx, py + k * dy + (thick + gap) * ny + off * fy, pz + k * dz + (thick + gap) * nz + off * fz,
                    nx, ny, nz, ny * dz - nz * dy + ex, nz * dx - nx * dz + ey, nx * dy - ny * dx + ez, thick, size, size);

                // Act + Assert
                if (!cone.Overlaps(Slab(0))) touching++;
                if (cone.Overlaps(Slab(-1e-3))) entering++;
            }
            (touching, entering).Should().Be((3000, 3000));
        }

        [Fact]
        public void Cone_EdgeThroughTheApex_ThatStaysOutside_IsNoOverlap()
        {
            // Arrange: triangles with an edge through the apex, at more than the half angle from the axis both ways,
            // and the third vertex behind the apex. Rounding puts the point of the edge at the apex a little off it.
            var rng = new Random(281);
            int tested = 0;
            for (int i = 0; i < 3000; i++)
            {
                double px = (rng.NextDouble() - 0.5) * 100, py = (rng.NextDouble() - 0.5) * 100, pz = (rng.NextDouble() - 0.5) * 100;
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5;
                double ex = rng.NextDouble() - 0.5, ey = rng.NextDouble() - 0.5, ez = rng.NextDouble() - 0.5;
                Unit(ref dx, ref dy, ref dz);
                Unit(ref ex, ref ey, ref ez);
                double angle = 0.1 + rng.NextDouble() * 0.6, between = Math.Acos(dx * ex + dy * ey + dz * ez);
                if (between < angle + 0.05 || between > Math.PI - angle - 0.05) continue;
                tested++;
                var cone = new ConeVolume(px, py, pz, dx, dy, dz, 50, angle);
                double k1 = 1 + rng.NextDouble() * 20, k2 = 1 + rng.NextDouble() * 20;
                var triangle = new Triangle(px - k1 * ex, py - k1 * ey, pz - k1 * ez, px + k2 * ex, py + k2 * ey, pz + k2 * ez,
                    px - 30 * dx, py - 30 * dy, pz - 30 * dz);

                // Act + Assert
                cone.Overlaps(triangle).Should().BeFalse($"triangle {i} only touches the apex");
                cone.Overlaps(new Triangle(triangle.AX, triangle.AY, triangle.AZ, triangle.BX, triangle.BY, triangle.BZ, px + 30 * dx, py + 30 * dy, pz + 30 * dz))
                    .Should().BeTrue($"triangle {i} holds the axis");
            }
            tested.Should().BeGreaterThan(1000);
        }

        [Fact]
        public void Cone_NodeTest_SkipsBoxesBesideIt()
        {
            // Arrange: a narrow cone along the diagonal, whose bounds are a cube it fills only a little
            var cone = new ConeVolume(0, 0, 0, 1, 1, 1, 100, 0.1);
            Box3 Cube(double x, double y, double z) => new Box3 { MinX = x, MinY = y, MinZ = z, MaxX = x + 5, MaxY = y + 5, MaxZ = z + 5 };

            // Act + Assert
            cone.MayOverlap(Cube(30, 30, 30)).Should().BeTrue();
            cone.MayOverlap(Cube(40, 5, 5)).Should().BeFalse("it is beside the cone");
            cone.MayOverlap(Cube(5, 40, 20)).Should().BeFalse("it is beside the cone");
            cone.MayOverlap(Cube(-10, -10, -10)).Should().BeFalse("it is behind the apex");
            cone.MayOverlap(Cube(60, 60, 60)).Should().BeFalse("it is beyond the base");
        }
    }
}
