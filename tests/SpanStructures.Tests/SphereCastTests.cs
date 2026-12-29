using System;
using System.Collections.Generic;
using System.Linq;
using FluentAssertions;
using Xunit;

namespace SpanStructures.Tests
{
    /// <summary>
    /// <see cref="SphereCast"/> and the <c>SweepSphere</c> tests of the primitives: known distances, agreement with the ray
    /// at radius 0 and with a root search on the distance function, and <c>CastClosest</c> and <c>CastAny</c> of both
    /// trees against a loop over every primitive.
    /// </summary>
    public class SphereCastTests
    {
        private const int N = 800, CastCount = 300;
        private const double Inf = double.PositiveInfinity;
        private static readonly double S2 = Math.Sqrt(0.5), S3 = Math.Sqrt(1.0 / 3);

        private struct SkipSome : IRayFilter
        {
            public double MinT;
            public bool Accept(int index, double t) => index % 3 != 0 && t >= MinT;
        }

        /// <summary>A sphere cast that counts its calls, to show that the tree passes the cast by reference and prunes.</summary>
        private struct Counting : ICastQuery<Sphere4>
        {
            public SphereCast Inner;
            public int NodeTests, ItemTests;
            public double Enter(in Box3 nodeBox, double tMax) { NodeTests++; return Inner.Enter(nodeBox, tMax); }
            public double Hit(in Sphere4 item) { ItemTests++; return Inner.Hit(item); }
        }

        /// <summary>A miss is +inf or, for NaN input, NaN: neither is a distance the trees accept.</summary>
        private static void Miss(double t) => (t < Inf).Should().BeFalse();

        private static long Bits(double d) => BitConverter.DoubleToInt64Bits(d);

        private static SphereCast Along(double ox, double oy, double oz, double dx, double dy, double dz, double r) =>
            new SphereCast(ox, oy, oz, dx, dy, dz, r);

        [Fact]
        public void SphereAndCapsuleAreHitAtTheSumOfTheRadii()
        {
            new Sphere4(5, 0, 0, 1).SweepSphere(new RayQuery(0, 0, 0, 1, 0, 0), 0.5).Should().Be(3.5);
            new Sphere4(5, 0, 0, 0).SweepSphere(new RayQuery(0, 0, 0, 1, 0, 0), 0.5).Should().Be(4.5, "a point is hit by a sphere");
            new Sphere4(5, 1.5, 0, 1).SweepSphere(new RayQuery(0, 0, 0, 1, 0, 0), 0.5).Should().Be(5, "touching is a hit");
            new Sphere4(5, 1.5001, 0, 1).SweepSphere(new RayQuery(0, 0, 0, 1, 0, 0), 0.5).Should().Be(Inf);
            new Sphere4(1, 0, 0, 1).SweepSphere(new RayQuery(0, 2.5, 0, 0, 0, 1), 0.5).Should().Be(Inf);
            new Sphere4(1, 0, 0, 1).SweepSphere(new RayQuery(0, 1, 0, 0, 0, 1), 0.5).Should().Be(0, "it overlaps at the start");
            new Sphere4(-5, 0, 0, 1).SweepSphere(new RayQuery(0, 0, 0, 1, 0, 0), 0.5).Should().Be(Inf, "it is behind");
            new Sphere4(5, 0, 0, -1).SweepSphere(new RayQuery(0, 0, 0, 1, 0, 0), 3).Should().Be(3, "a negative R shrinks the match");
            new Sphere4(5, 0, 0, -1).SweepSphere(new RayQuery(0, 0, 0, 1, 0, 0), 1).Should().Be(Inf);

            var capsule = new Capsule(5, -2, 0, 5, 2, 0, 1);
            capsule.SweepSphere(new RayQuery(0, 0, 0, 1, 0, 0), 0.5).Should().Be(3.5);
            capsule.SweepSphere(new RayQuery(0, 3, 0, 1, 0, 0), 0.5).Should().BeApproximately(5 - Math.Sqrt(1.25), 1e-12, "it meets the end sphere");
            capsule.SweepSphere(new RayQuery(0, 3.5, 0, 1, 0, 0), 0.5).Should().Be(5);
            capsule.SweepSphere(new RayQuery(0, 3.6, 0, 1, 0, 0), 0.5).Should().Be(Inf);
        }

        [Fact]
        public void BoxIsHitOnFacesEdgesAndCorners()
        {
            var box = new Aabb(0, 0, 0, 1, 1, 1);
            box.SweepSphere(new RayQuery(-5, 0.5, 0.5, 1, 0, 0), 1).Should().Be(4, "face");
            box.SweepSphere(new RayQuery(0.5, 0.5, 7, 0, 0, -1), 0.25).Should().Be(5.75, "face");
            // toward the edge x = 0, y = 0 and the corner at the origin, along their diagonals
            box.SweepSphere(new RayQuery(-5, -5, 0.5, S2, S2, 0), 1).Should().BeApproximately(5 * Math.Sqrt(2) - 1, 1e-12, "edge");
            box.SweepSphere(new RayQuery(-5, -5, -5, S3, S3, S3), 1).Should().BeApproximately(5 * Math.Sqrt(3) - 1, 1e-12, "corner");
            // past the edge: the grown box is entered, the rounded edge is missed
            box.SweepSphere(new RayQuery(-5, -0.9, -0.9, 1, 0, 0), 1).Should().Be(Inf);
            box.SweepSphere(new RayQuery(-5, -0.7, -0.7, 1, 0, 0), 1).Should().BeApproximately(5 - Math.Sqrt(1 - 0.98), 1e-12);
            // beside a corner, the sphere slides past it and meets the edge further on
            box.SweepSphere(new RayQuery(-0.9, -0.9, -0.5, 0, 0, 1), 1).Should().Be(Inf);
            box.SweepSphere(new RayQuery(-0.6, -0.6, -5, 0, 0, 1), 1).Should().BeApproximately(5 - Math.Sqrt(1 - 0.72), 1e-12);
            // starts
            box.SweepSphere(new RayQuery(0.5, 0.5, 0.5, 1, 0, 0), 1).Should().Be(0, "inside");
            box.SweepSphere(new RayQuery(-1, 0.5, 0.5, 0, 1, 0), 1).Should().Be(0, "touching a face");
            box.SweepSphere(new RayQuery(-0.9, -0.9, 0.5, 0, 0, 1), 1).Should().Be(Inf, "in the notch beside an edge, moving along it");
            box.SweepSphere(new RayQuery(-0.9, -0.9, 0.5, S2, S2, 0), 1).Should().BeApproximately(0.9 * Math.Sqrt(2) - 1, 1e-12, "out of the notch");
            // a flat box is a rectangle
            new Aabb(0, 0, 0, 1, 1, 0).SweepSphere(new RayQuery(0.5, 0.5, 5, 0, 0, -1), 1).Should().Be(4);
            new Aabb(0, 0, 0, 1, 1, 0).SweepSphere(new RayQuery(-5, 0.5, 0, 1, 0, 0), 1).Should().Be(4);
            new Aabb(1, 0, 0, 0, 1, 1).SweepSphere(new RayQuery(-5, 0.5, 0.5, 1, 0, 0), 1).Should().Be(Inf, "invalid");
        }

        [Fact]
        public void TriangleIsHitOnFaceEdgesAndVertices()
        {
            var tri = new Triangle(0, 0, 0, 1, 0, 0, 0, 1, 0);
            tri.SweepSphere(new RayQuery(0.2, 0.2, 5, 0, 0, -1), 1).Should().Be(4, "face from above");
            tri.SweepSphere(new RayQuery(0.2, 0.2, -5, 0, 0, 1), 1).Should().Be(4, "face from below");
            tri.SweepSphere(new RayQuery(0.5, -5, 0, 0, 1, 0), 1).Should().Be(4, "edge AB");
            tri.SweepSphere(new RayQuery(-5, -5, 0, S2, S2, 0), 1).Should().BeApproximately(5 * Math.Sqrt(2) - 1, 1e-12, "vertex A");
            tri.SweepSphere(new RayQuery(0.5, -0.6, 5, 0, 0, -1), 1).Should().BeApproximately(5 - 0.8, 1e-12, "edge AB from above");
            tri.SweepSphere(new RayQuery(0.5, -1.1, 5, 0, 0, -1), 1).Should().Be(Inf);
            tri.SweepSphere(new RayQuery(0.2, 0.2, 5, 0, 0, 1), 1).Should().Be(Inf, "moving away");
            tri.SweepSphere(new RayQuery(0.2, 0.2, 5, 1, 0, 0), 1).Should().Be(Inf, "parallel, out of reach");
            tri.SweepSphere(new RayQuery(-5, 0.2, 0.5, 1, 0, 0), 1).Should().BeApproximately(5 - Math.Sqrt(0.75), 1e-12, "parallel, within reach");
            tri.SweepSphere(new RayQuery(0.2, 0.2, 0.5, 1, 0, 0), 1).Should().Be(0, "overlapping at the start");
            tri.SweepSphere(new RayQuery(0.2, 0.2, 1, 1, 0, 0), 1).Should().Be(0, "touching at the start");
            new Triangle(0, 0, 0, 1, 0, 0, 2, 0, 0).SweepSphere(new RayQuery(0.5, -5, 0, 0, 1, 0), 1).Should().Be(Inf, "degenerate");
        }

        [Fact]
        public void ShapeUsesTheTestOfItsPrimitive()
        {
            var cast = Along(-5, 0.5, 0.5, 1, 0, 0, 1);
            cast.Hit((Shape)new Sphere4(5, 0.5, 0.5, 1)).Should().Be(8);
            cast.Hit((Shape)new Aabb(0, 0, 0, 1, 1, 1)).Should().Be(4);
            cast.Hit((Shape)new Capsule(5, 0.5, -2, 5, 0.5, 2, 1)).Should().Be(8);
            cast.Hit((Shape)new Triangle(3, -5, -5, 3, 5, -5, 3, 0, 5)).Should().Be(7);
            cast.Hit(default(Shape)).Should().Be(Inf);
            cast.Hit(new Shape(new Sphere4(5, 0.5, 0.5, 1)) { Type = (ShapeType)99 }).Should().Be(Inf);
        }

        [Theory]
        [InlineData(-1.0)]
        [InlineData(double.NaN)]
        [InlineData(double.NegativeInfinity)]
        public void InvalidRadiusHitsNothing(double r)
        {
            var ray = new RayQuery(-5, 0.5, 0.5, 1, 0, 0);
            new Sphere4(5, 0.5, 0.5, 1).SweepSphere(ray, r).Should().Be(Inf);
            new Aabb(0, 0, 0, 1, 1, 1).SweepSphere(ray, r).Should().Be(Inf);
            new Capsule(5, 0.5, -2, 5, 0.5, 2, 1).SweepSphere(ray, r).Should().Be(Inf);
            new Triangle(3, -5, -5, 3, 5, -5, 3, 0, 5).SweepSphere(ray, r).Should().Be(Inf);
        }

        [Fact]
        public void NaNNeverHits()
        {
            double nan = double.NaN;
            var ray = new RayQuery(-5, 0.5, 0.5, 1, 0, 0);
            Miss(new Sphere4(nan, 0.5, 0.5, 1).SweepSphere(ray, 1));
            Miss(new Aabb(0, nan, 0, 1, 1, 1).SweepSphere(ray, 1));
            Miss(new Capsule(5, 0.5, nan, 5, 0.5, 2, 1).SweepSphere(ray, 1));
            Miss(new Triangle(3, -5, -5, 3, nan, -5, 3, 0, 5).SweepSphere(ray, 1));
            foreach (var bad in new[] { new RayQuery(nan, 0.5, 0.5, 1, 0, 0), new RayQuery(-5, 0.5, 0.5, nan, 0, 0) })
            {
                Miss(new Sphere4(5, 0.5, 0.5, 1).SweepSphere(bad, 1));
                Miss(new Aabb(0, 0, 0, 1, 1, 1).SweepSphere(bad, 1));
                Miss(new Capsule(5, 0.5, -2, 5, 0.5, 2, 1).SweepSphere(bad, 1));
                Miss(new Triangle(3, -5, -5, 3, 5, -5, 3, 0, 5).SweepSphere(bad, 1));
            }
        }

        /// <summary>Casts that start near a primitive of the scene, in a random direction.</summary>
        private static (SphereCast Cast, double MaxT)[] RandomCasts<T, TOps>(T[] items, int count, int seed, double maxR = 3e4)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var rng = new Random(seed);
            var ops = default(TOps);
            var casts = new (SphereCast, double)[count];
            for (int i = 0; i < count; i++)
            {
                ops.Centroid(items[rng.Next(items.Length)], out double x, out double y, out double z);
                if (double.IsNaN(x + y + z)) x = y = z = 0;
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5;
                double l = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                double r = i % 10 == 0 ? 0 : rng.NextDouble() * maxR;
                double U() => (rng.NextDouble() - 0.5) * 2e5;
                casts[i] = (new SphereCast(x + U(), y + U(), z + U(), dx / l, dy / l, dz / l, r), i % 3 == 0 ? 1e5 : Inf);
            }
            return casts;
        }

        private static (int Index, double T) BruteForce<T, TQ>(T[] items, TQ cast, double maxT, Func<int, double, bool> accept = null)
            where T : unmanaged where TQ : struct, ICastQuery<T>
        {
            int best = -1;
            double bestT = maxT;
            for (int i = 0; i < items.Length; i++)
            {
                double t = cast.Hit(items[i]);
                if (t < Inf && t <= maxT && (best < 0 || t < bestT) && (accept == null || accept(i, t))) { best = i; bestT = t; }
            }
            return (best, bestT);
        }

        /// <summary>
        /// Every cast on flat trees with leaf sizes 1, 4 and 16 and on a dynamic tree with fat boxes must give the index
        /// and the bits of the distance that a loop over the items gives, with and without a filter.
        /// </summary>
        private static void AssertMatchesBruteForce<T, TOps>(T[] items, (SphereCast Cast, double MaxT)[] casts)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            RunAll<T, TOps, Adapter<T>>(items, casts.Select(c => (new Adapter<T> { Cast = c.Cast }, c.MaxT)).ToArray());
        }

        /// <summary>Calls SphereCast through the interface for a generic T. Boxing happens only in this test helper.</summary>
        private struct Adapter<T> : ICastQuery<T> where T : unmanaged
        {
            public SphereCast Cast;
            public double Enter(in Box3 nodeBox, double tMax) => Cast.Enter(nodeBox, tMax);
            public double Hit(in T item) => ((ICastQuery<T>)(object)Cast).Hit(item);
        }

        private static void RunAll<T, TOps, TQ>(T[] items, (TQ Cast, double MaxT)[] casts)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T> where TQ : struct, ICastQuery<T>
        {
            var flats = new[] { 1, 4, 16 }.Select(leafSize =>
            {
                var bvh = new FlatPrimitiveBvh<T, TOps> { LeafSize = leafSize };
                bvh.Build(items);
                return bvh;
            }).ToArray();
            var dynamic = new DynamicPrimitiveTree<T, TOps>(marginAbsolute: 2000, marginRelative: 0.1);
            for (int i = 0; i < items.Length; i++) dynamic.CreateProxy(items[i], i);

            int hits = 0, limited = 0;
            for (int q = 0; q < casts.Length; q++)
            {
                TQ cast = casts[q].Cast;
                double maxT = casts[q].MaxT;
                var expected = BruteForce(items, cast, maxT);
                var filter = new SkipSome { MinT = 2e4 };
                var expectedFiltered = BruteForce(items, cast, maxT, (i, t) => i % 3 != 0 && t >= 2e4);
                if (expected.Index >= 0) hits++;
                if (expected.Index < 0 && BruteForce(items, cast, Inf).Index >= 0) limited++;

                foreach (var bvh in flats)
                {
                    string why = $"flat tree with leaf size {bvh.LeafSize}, cast {q}";
                    int index = bvh.CastClosest(ref cast, maxT, out double t);
                    (index, Bits(t)).Should().Be((expected.Index, Bits(expected.T)), why);
                    bvh.CastAny(ref cast, maxT).Should().Be(expected.Index >= 0, why);
                    index = bvh.CastClosest(ref cast, maxT, ref filter, out t);
                    (index, Bits(t)).Should().Be((expectedFiltered.Index, Bits(expectedFiltered.T)), why + ", filtered");
                    bvh.CastAny(ref cast, maxT, ref filter).Should().Be(expectedFiltered.Index >= 0, why + ", filtered");
                }
                {
                    string why = $"dynamic tree, cast {q}";
                    int index = dynamic.CastClosest(ref cast, maxT, out double t);
                    (index, Bits(t)).Should().Be((expected.Index, Bits(expected.T)), why);
                    dynamic.CastAny(ref cast, maxT).Should().Be(expected.Index >= 0, why);
                    index = dynamic.CastClosest(ref cast, maxT, ref filter, out t);
                    (index, Bits(t)).Should().Be((expectedFiltered.Index, Bits(expectedFiltered.T)), why + ", filtered");
                    dynamic.CastAny(ref cast, maxT, ref filter).Should().Be(expectedFiltered.Index >= 0, why + ", filtered");
                }
            }
            hits.Should().BeGreaterThan(casts.Length / 5, "many casts should hit something");
            hits.Should().BeLessThan(casts.Length, "some casts should miss");
            limited.Should().BeGreaterThan(0, "some casts should be cut off by maxT");
        }

        [Fact]
        public void SpheresMatchBruteForce()
        {
            var items = BvhTestData.RandomSpheres(N, 11);
            AssertMatchesBruteForce<Sphere4, SphereOps>(items, RandomCasts<Sphere4, SphereOps>(items, CastCount, 12));
        }

        [Fact]
        public void BoxesMatchBruteForce()
        {
            var items = AabbTests.RandomBoxes(N, 13);
            AssertMatchesBruteForce<Aabb, AabbOps>(items, RandomCasts<Aabb, AabbOps>(items, CastCount, 14));
        }

        [Fact]
        public void CapsulesMatchBruteForce()
        {
            var items = CapsuleTests.RandomCapsules(N, 15);
            AssertMatchesBruteForce<Capsule, CapsuleOps>(items, RandomCasts<Capsule, CapsuleOps>(items, CastCount, 16));
        }

        [Fact]
        public void TrianglesMatchBruteForce()
        {
            var items = TriangleTests.RandomTriangles(N, 17);
            AssertMatchesBruteForce<Triangle, TriangleOps>(items, RandomCasts<Triangle, TriangleOps>(items, CastCount, 18));
        }

        [Fact]
        public void ShapesMatchBruteForce()
        {
            var items = ShapeTests.RandomShapes(N, 19, BvhTestData.Side);
            AssertMatchesBruteForce<Shape, ShapeOps>(items, RandomCasts<Shape, ShapeOps>(items, CastCount, 20));
        }

        /// <summary>With R = 0 the cast is the ray cast: the same index and the same bits, on both trees.</summary>
        private static void AssertZeroRadiusIsTheRay<T, TOps>(T[] items) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var bvh = new FlatPrimitiveBvh<T, TOps>();
            bvh.Build(items);
            var dynamic = new DynamicPrimitiveTree<T, TOps>(marginAbsolute: 2000, marginRelative: 0.1);
            for (int i = 0; i < items.Length; i++) dynamic.CreateProxy(items[i], i);
            var ops = default(TOps);
            int hits = 0;
            foreach (var (c, maxT) in RandomCasts<T, TOps>(items, CastCount, 21))
            {
                var cast = new Adapter<T> { Cast = new SphereCast(c.Ray, 0) };
                foreach (var item in items) Bits(cast.Hit(item)).Should().Be(Bits(ops.Ray(item, c.Ray)));
                int ray = bvh.RayCastClosest(c.Ray, maxT, out double rayT);
                int index = bvh.CastClosest(ref cast, maxT, out double t);
                (index, Bits(t)).Should().Be((ray, Bits(rayT)));
                bvh.CastAny(ref cast, maxT).Should().Be(bvh.RayCastAny(c.Ray, maxT));
                ray = dynamic.RayCastClosest(c.Ray, maxT, out rayT);
                index = dynamic.CastClosest(ref cast, maxT, out t);
                (index, Bits(t)).Should().Be((ray, Bits(rayT)));
                dynamic.CastAny(ref cast, maxT).Should().Be(dynamic.RayCastAny(c.Ray, maxT));
                if (index >= 0) hits++;
            }
            hits.Should().BeGreaterThan(0);
        }

        [Fact]
        public void ZeroRadiusIsTheRayCast()
        {
            AssertZeroRadiusIsTheRay<Sphere4, SphereOps>(BvhTestData.RandomSpheres(N, 31));
            AssertZeroRadiusIsTheRay<Aabb, AabbOps>(AabbTests.RandomBoxes(N, 32));
            AssertZeroRadiusIsTheRay<Capsule, CapsuleOps>(CapsuleTests.RandomCapsules(N, 33));
            AssertZeroRadiusIsTheRay<Triangle, TriangleOps>(TriangleTests.RandomTriangles(N, 34));
            AssertZeroRadiusIsTheRay<Shape, ShapeOps>(ShapeTests.RandomShapes(N, 35, BvhTestData.Side));
        }

        /// <summary>
        /// The distance from a point moving along a line to a convex primitive is a convex function of t, so its first
        /// crossing of r is found by a ternary search for the minimum and a bisection before it. Returns the crossing,
        /// +inf for a miss, and the depth by which the sphere enters the primitive at its closest.
        /// </summary>
        private static (double T, double Depth) Reference<T, TOps>(in T item, in RayQuery q, double r)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var ops = default(TOps);
            T p = item;
            RayQuery ray = q;
            double G(double t) => ops.Distance(p, ray.OX + t * ray.DX, ray.OY + t * ray.DY, ray.OZ + t * ray.DZ);
            double g0 = G(0);
            if (g0 <= r) return (0, r - g0);
            double lo = 0, hi = 4e6;
            for (int i = 0; i < 200; i++)
            {
                double a = lo + (hi - lo) / 3, b = hi - (hi - lo) / 3;
                if (G(a) <= G(b)) hi = b; else lo = a;
            }
            double tMin = 0.5 * (lo + hi), depth = r - G(tMin);
            if (!(depth >= 0)) return (Inf, depth);
            lo = 0; hi = tMin;
            for (int i = 0; i < 100; i++)
            {
                double mid = 0.5 * (lo + hi);
                if (G(mid) <= r) hi = mid; else lo = mid;
            }
            return (hi, depth);
        }

        /// <summary>
        /// SweepSphere against the root search, for casts aimed near each primitive. Casts that graze, where a small
        /// error in the distance moves the crossing far or turns a hit into a miss, are left out.
        /// </summary>
        private static void AssertMatchesRootSearch<T, TOps>(T[] items, int seed)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var rng = new Random(seed);
            var ops = default(TOps);
            int hits = 0, misses = 0, starts = 0;
            double U(double size) => (rng.NextDouble() - 0.5) * size;
            for (int k = 0; k < 20_000; k++)
            {
                T item = items[rng.Next(items.Length)];
                ops.Centroid(item, out double cx, out double cy, out double cz);
                double ox = cx + U(2e5), oy = cy + U(2e5), oz = cz + U(2e5);
                double dx = cx + U(8e4) - ox, dy = cy + U(8e4) - oy, dz = cz + U(8e4) - oz;
                double l = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                var cast = new Adapter<T> { Cast = new SphereCast(ox, oy, oz, dx / l, dy / l, dz / l, 10 + rng.NextDouble() * 3e4) };
                var (expected, depth) = Reference<T, TOps>(item, cast.Cast.Ray, cast.Cast.R);
                if (!(Math.Abs(depth) > 1)) continue;
                double t = cast.Hit(item);
                if (expected == Inf) { t.Should().Be(Inf, $"case {k}"); misses++; }
                else if (expected == 0) { t.Should().Be(0, $"case {k}"); starts++; }
                else { t.Should().BeApproximately(expected, 1e-3, $"case {k}, depth {depth}"); hits++; }
            }
            hits.Should().BeGreaterThan(2000);
            misses.Should().BeGreaterThan(2000);
            starts.Should().BeGreaterThan(100);
        }

        [Fact]
        public void SweepsMatchARootSearchOnTheDistance()
        {
            AssertMatchesRootSearch<Sphere4, SphereOps>(BvhTestData.RandomSpheres(200, 41), 42);
            AssertMatchesRootSearch<Aabb, AabbOps>(AabbTests.RandomBoxes(200, 43), 44);
            AssertMatchesRootSearch<Capsule, CapsuleOps>(CapsuleTests.RandomCapsules(200, 45).Where(c => c.R >= 0).ToArray(), 46);
            AssertMatchesRootSearch<Triangle, TriangleOps>(TriangleTests.RandomTriangles(200, 47).Where(t => t.IsValid).ToArray(), 48);
        }

        [Fact]
        public void HitAtExactlyMaxTCountsAndTiesGoToTheLowestIndex()
        {
            var spheres = new[] { new Sphere4(20, 0, 0, 1), new Sphere4(10, 3, 0, 1), new Sphere4(10, -3, 0, 1), new Sphere4(10, 0, 0, 0.5) };
            var bvh = new FlatSphereBvh { LeafSize = 1 };
            bvh.Build(spheres);
            var tree = new DynamicSphereTree();
            for (int i = 0; i < spheres.Length; i++) tree.CreateProxy(spheres[i], i);

            // radius 2: spheres 1 and 2 are touched in passing at t = 10, sphere 3 at t = 7.5
            var cast = Along(0, 0, 0, 1, 0, 0, 2);
            bvh.CastClosest(ref cast, 100, out double t).Should().Be(3);
            t.Should().Be(7.5);
            bvh.CastClosest(ref cast, 7.5, out t).Should().Be(3, "a hit at maxT counts");
            bvh.CastAny(ref cast, 7.5).Should().BeTrue();
            bvh.CastClosest(ref cast, 7.4, out t).Should().Be(-1);
            t.Should().Be(7.4, "hitT is maxT on a miss");
            bvh.CastAny(ref cast, 7.4).Should().BeFalse();
            tree.CastClosest(ref cast, 7.5, out t).Should().Be(3);
            tree.CastClosest(ref cast, 7.4, out t).Should().Be(-1);

            var skip3 = new SkipIndex { Index = 3 };
            bvh.CastClosest(ref cast, 100, ref skip3, out t).Should().Be(1, "of two hits at the same distance the lower index wins");
            t.Should().Be(10);
            tree.CastClosest(ref cast, 100, ref skip3, out t).Should().Be(1);
            t.Should().Be(10);
        }

        private struct SkipIndex : IRayFilter
        {
            public int Index;
            public bool Accept(int index, double t) => index != Index;
        }

        [Fact]
        public void EmptyTreesAndInvalidCastsHitNothing()
        {
            var cast = Along(0, 0, 0, 1, 0, 0, 2);
            var empty = new FlatSphereBvh();
            empty.Build(Array.Empty<Sphere4>());
            empty.CastClosest(ref cast, 50, out double t).Should().Be(-1);
            t.Should().Be(50);
            empty.CastAny(ref cast, 50).Should().BeFalse();
            var tree = new DynamicSphereTree();
            tree.CastClosest(ref cast, 50, out t).Should().Be(-1);
            tree.CastAny(ref cast, 50).Should().BeFalse();

            var bvh = new FlatSphereBvh();
            bvh.Build(BvhTestData.RandomSpheres(100, 5));
            foreach (double r in new[] { -1, double.NaN })
            {
                var bad = Along(0, 0, 0, 1, 0, 0, r);
                bvh.CastClosest(ref bad, Inf, out _).Should().Be(-1);
                bvh.CastAny(ref bad, Inf).Should().BeFalse();
            }
            var nan = Along(double.NaN, 0, 0, 1, 0, 0, 1e5);
            bvh.CastClosest(ref nan, Inf, out _).Should().Be(-1);
        }

        [Fact]
        public void CastIsPassedByReferenceAndPrunes()
        {
            var spheres = BvhTestData.RandomSpheres(4000, 7);
            var bvh = new FlatSphereBvh();
            bvh.Build(spheres);
            var counting = new Counting { Inner = new SphereCast(spheres[0].X + 5e4, spheres[0].Y, spheres[0].Z, -1, 0, 0, 1000) };
            bvh.CastClosest(ref counting, Inf, out double t).Should().BeGreaterOrEqualTo(0);
            counting.NodeTests.Should().BeGreaterThan(0);
            counting.ItemTests.Should().BeInRange(1, 400, "most of the tree is skipped");
        }

        [Fact]
        public void StaticSphereOverloadsMatchTheOwners()
        {
            var spheres = BvhTestData.RandomSpheres(N, 51);
            var bvh = new FlatSphereBvh();
            bvh.Build(spheres);
            var nodes = new FlatBvhNode[FlatBvh.MaxNodes(N)];
            var prims = new Sphere4[N];
            int[] leafToInput = new int[N], inputToLeaf = new int[N];
            int count = FlatBvh.Build(spheres, nodes, prims, leafToInput, inputToLeaf);

            var state = default(DynamicTreeState);
            var treeNodes = new DynamicTreeNode[4 * N];
            var treePrims = new Sphere4[4 * N];
            DynamicTree.Initialize(ref state, treeNodes, 100, 0.1);
            var owner = new DynamicSphereTree(marginAbsolute: 100, marginRelative: 0.1);
            for (int i = 0; i < N; i++)
            {
                DynamicTree.CreateProxy(ref state, treeNodes, treePrims, spheres[i], i);
                owner.CreateProxy(spheres[i], i);
            }

            var filter = new SkipSome { MinT = 2e4 };
            foreach (var (c, maxT) in RandomCasts<Sphere4, SphereOps>(spheres, 100, 52))
            {
                SphereCast cast = c;
                int expected = bvh.CastClosest(ref cast, maxT, out double expectedT);
                FlatBvh.CastClosest(nodes.AsSpan(0, count), prims, leafToInput, ref cast, maxT, out double t).Should().Be(expected);
                Bits(t).Should().Be(Bits(expectedT));
                FlatBvh.CastAny(nodes.AsSpan(0, count), prims, leafToInput, ref cast, maxT).Should().Be(expected >= 0);
                int filtered = bvh.CastClosest(ref cast, maxT, ref filter, out expectedT);
                FlatBvh.CastClosest(nodes.AsSpan(0, count), prims, leafToInput, ref cast, maxT, ref filter, out t).Should().Be(filtered);
                Bits(t).Should().Be(Bits(expectedT));
                FlatBvh.CastAny(nodes.AsSpan(0, count), prims, leafToInput, ref cast, maxT, ref filter).Should().Be(filtered >= 0);

                expected = owner.CastClosest(ref cast, maxT, out expectedT);
                DynamicTree.CastClosest(state, treeNodes, treePrims, ref cast, maxT, out t).Should().Be(expected);
                Bits(t).Should().Be(Bits(expectedT));
                DynamicTree.CastAny(state, treeNodes, treePrims, ref cast, maxT).Should().Be(expected >= 0);
                filtered = owner.CastClosest(ref cast, maxT, ref filter, out expectedT);
                DynamicTree.CastClosest(state, treeNodes, treePrims, ref cast, maxT, ref filter, out t).Should().Be(filtered);
                Bits(t).Should().Be(Bits(expectedT));
                DynamicTree.CastAny(state, treeNodes, treePrims, ref cast, maxT, ref filter).Should().Be(filtered >= 0);
            }
        }

        [Fact]
        public void CastsDoNotAllocate()
        {
            var shapes = ShapeTests.RandomShapes(N, 61, BvhTestData.Side);
            var bvh = new FlatPrimitiveBvh<Shape, ShapeOps>();
            bvh.Build(shapes);
            var tree = new DynamicPrimitiveTree<Shape, ShapeOps>(marginAbsolute: 100);
            for (int i = 0; i < N; i++) tree.CreateProxy(shapes[i], i);
            var casts = RandomCasts<Shape, ShapeOps>(shapes, 50, 62);
            var filter = new SkipSome { MinT = 2e4 };

            long Run()
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                for (int q = 0; q < casts.Length; q++)
                {
                    SphereCast cast = casts[q].Cast;
                    bvh.CastClosest(ref cast, casts[q].MaxT, out _);
                    bvh.CastClosest(ref cast, casts[q].MaxT, ref filter, out _);
                    bvh.CastAny(ref cast, casts[q].MaxT);
                    tree.CastClosest(ref cast, casts[q].MaxT, out _);
                    tree.CastAny(ref cast, casts[q].MaxT, ref filter);
                }
                return GC.GetAllocatedBytesForCurrentThread() - before;
            }
            Run();
            Run().Should().Be(0);
        }
    }
}
