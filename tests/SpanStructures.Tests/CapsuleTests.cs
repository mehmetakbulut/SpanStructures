using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using FluentAssertions;
using SpanStructures;
using Xunit;

namespace SpanStructures.Tests
{
    public class CapsuleTests
    {
        /// <summary>Random capsules; every 9th is degenerate (A == B), every 5th axis-aligned, every 11th has a negative and every 13th a zero radius.</summary>
        internal static Capsule[] RandomCapsules(int n, int seed, double side = BvhTestData.Side)
        {
            var rng = new Random(seed);
            var c = new Capsule[n];
            for (int i = 0; i < n; i++)
            {
                double x = (rng.NextDouble() - 0.5) * side, y = (rng.NextDouble() - 0.5) * side, z = (rng.NextDouble() - 0.5) * side;
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5;
                if (i % 5 == 1) { dx = 1; dy = 0; dz = 0; }
                double l = Math.Sqrt(dx * dx + dy * dy + dz * dz), h = i % 9 == 4 ? 0 : rng.NextDouble() * 20_000 / l;
                double r = 100 + rng.NextDouble() * 20_000;
                if (i % 11 == 7) r = -r;
                if (i % 13 == 6) r = 0;
                c[i] = new Capsule(x - dx * h, y - dy * h, z - dz * h, x + dx * h, y + dy * h, z + dz * h, r);
            }
            return c;
        }

        /// <summary>Queries whose point lies inside a capsule: the oracle's sphere stand-in is end A with radius R.</summary>
        private static TestQuery[] Queries(Capsule[] caps, int count, int seed, double minR = 0, double maxR = 1e5) =>
            BvhTestData.RandomQueries(caps.Select(c => new Sphere4(c.AX, c.AY, c.AZ, c.R)).ToArray(), count, seed, minR, maxR);

        private static Capsule Scale(Capsule c, double k) => new Capsule(c.AX * k, c.AY * k, c.AZ * k, c.BX * k, c.BY * k, c.BZ * k, c.R * k);

        [Theory]
        [InlineData(1, 1)]
        [InlineData(37, 4)]
        [InlineData(2000, 1)]
        [InlineData(2000, 4)]
        [InlineData(2000, 16)]
        public void FlatBvh_RandomCapsules_MatchesBruteForce(int n, int leafSize)
        {
            // Arrange
            var caps = RandomCapsules(n, n + leafSize);
            var queries = Queries(caps, 200, 7, minR: -2e4);
            var bvh = new FlatPrimitiveBvh<Capsule, CapsuleOps> { LeafSize = leafSize };

            // Act
            bvh.Build(caps);
            var actual = PrimitiveHarness<Capsule, CapsuleOps>.Run(bvh, queries);

            // Assert
            actual.Should().BeEquivalentTo(PrimitiveHarness<Capsule, CapsuleOps>.BruteForce(caps, queries), o => o.WithStrictOrdering());
        }

        [Fact]
        public void DynamicTree_RandomCreateMoveDestroy_StaysValidAndMatchesBruteForce()
        {
            // Arrange
            var rng = new Random(11);
            var tree = new DynamicPrimitiveTree<Capsule, CapsuleOps>(4, marginAbsolute: 2_000, marginRelative: 0.25);
            var live = new Dictionary<int, (int proxy, Capsule capsule)>();
            var checkpoints = new List<(int validLeaves, int liveCount, Capsule[] caps, List<int> ids, TestQuery[] queries, QueryResults actual)>();
            int nextId = 0;

            // Act
            for (int step = 0; step < 4000; step++)
            {
                int op = rng.Next(10);
                if (op < 4 || live.Count < 10)
                {
                    var c = RandomCapsules(1, rng.Next())[0];
                    live[nextId] = (tree.CreateProxy(c, nextId), c);
                    nextId++;
                }
                else if (op < 8)
                {
                    var key = live.Keys.ElementAt(rng.Next(live.Count));
                    var (proxy, c) = live[key];
                    double dx = (rng.NextDouble() - 0.5) * 3e4;
                    c.AX += dx; c.BX += dx; c.BZ += (rng.NextDouble() - 0.5) * 1e4;
                    tree.MoveProxy(proxy, c);
                    live[key] = (proxy, c);
                }
                else
                {
                    var key = live.Keys.ElementAt(rng.Next(live.Count));
                    tree.DestroyProxy(live[key].proxy);
                    live.Remove(key);
                }
                if (step % 500 == 499)
                {
                    var ids = live.Keys.ToList();
                    var caps = ids.Select(k => live[k].capsule).ToArray();
                    var queries = Queries(caps, 50, step);
                    checkpoints.Add((tree.Validate(), live.Count, caps, ids, queries, PrimitiveHarness<Capsule, CapsuleOps>.Run(tree, queries)));
                }
            }

            // Assert
            foreach (var c in checkpoints)
            {
                c.validLeaves.Should().Be(c.liveCount);
                var expected = PrimitiveHarness<Capsule, CapsuleOps>.BruteForce(c.caps, c.queries, ids: c.ids);
                c.actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            }
        }

        [Fact]
        public void CapsuleOps_FollowsPrimitiveContract()
        {
            // Arrange
            var caps = RandomCapsules(150, 21);
            var queries = Queries(caps, 60, 22, minR: -2e4);

            // Act
            var errors = PrimitiveHarness<Capsule, CapsuleOps>.CheckContract(caps, queries, 1e-6, Scale, fatExempt: c => c.R < 0);

            // Assert
            errors.Should().BeEmpty();
        }

        [Fact]
        public void DegenerateCapsule_MatchesSphereBitForBit()
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(200, 31);
            for (int i = 0; i < spheres.Length; i += 4) spheres[i].R = -spheres[i].R;
            var caps = spheres.Select(s => new Capsule(s.X, s.Y, s.Z, s.X, s.Y, s.Z, s.R)).ToArray();
            var queries = BvhTestData.RandomQueries(spheres, 100, 32, minR: -2e4);
            var so = new SphereOps();
            var co = new CapsuleOps();

            // Act
            var mismatches = new List<string>();
            for (int i = 0; i < spheres.Length; i++)
            {
                foreach (var q in queries)
                {
                    var ray = new RayQuery(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ);
                    if (so.OverlapsSphere(spheres[i], q.X, q.Y, q.Z, q.R) != co.OverlapsSphere(caps[i], q.X, q.Y, q.Z, q.R)) mismatches.Add($"{i} sphere");
                    if (so.ContainsPoint(spheres[i], q.PX, q.PY, q.PZ) != co.ContainsPoint(caps[i], q.PX, q.PY, q.PZ)) mismatches.Add($"{i} point");
                    if (!Bits(so.Ray(spheres[i], ray), co.Ray(caps[i], ray))) mismatches.Add($"{i} ray");
                    if (!Bits(so.Distance(spheres[i], q.X, q.Y, q.Z), co.Distance(caps[i], q.X, q.Y, q.Z))) mismatches.Add($"{i} distance");
                }
                for (int j = 0; j < spheres.Length; j++)
                    if (so.Overlaps(spheres[i], spheres[j]) != co.Overlaps(caps[i], caps[j])) mismatches.Add($"{i} pair {j}");
                var sb = so.FatBounds(spheres[i], 100, 0.5);
                var cb = co.FatBounds(caps[i], 100, 0.5);
                if (!(sb.MinX == cb.MinX && sb.MinY == cb.MinY && sb.MinZ == cb.MinZ && sb.MaxX == cb.MaxX && sb.MaxY == cb.MaxY && sb.MaxZ == cb.MaxZ))
                    mismatches.Add($"{i} fat box");
            }

            // Assert
            mismatches.Should().BeEmpty();
        }

        [Fact]
        public void Predicates_KnownGeometry_GiveExactAnswers()
        {
            // Arrange: segments on a small integer grid with known distances; radii sum to that distance (touching) or just past it
            var x10 = new Capsule(0, 0, 0, 10, 0, 0, 1);
            Capsule C(double ax, double ay, double az, double bx, double by, double bz, double r) => new Capsule(ax, ay, az, bx, by, bz, r);
            var ops = new CapsuleOps();

            // Act
            var results = new
            {
                ParallelTouching = ops.Overlaps(x10, C(5, 3, 0, 15, 3, 0, 2)),
                ParallelCrossing = ops.Overlaps(x10, C(5, 3, 0, 15, 3, 0, 2.001)),
                SkewTouching = ops.Overlaps(x10, C(5, -5, 4, 5, 5, 4, 3)),
                SkewCrossing = ops.Overlaps(x10, C(5, -5, 4, 5, 5, 4, 3.001)),
                CollinearGapTouching = ops.Overlaps(C(0, 0, 0, 1, 0, 0, 1), C(3, 0, 0, 5, 0, 0, 1)),
                EndToInterior = ops.Overlaps(C(0, 0, 0, 0, 0, 10, 1), C(3, 0, 5, 3, 0, 20, 2.5)),
                CrossingSegments = ops.Overlaps(x10, C(5, -5, 0, 5, 5, 0, 0.001)),
                PointOnSurface = ops.ContainsPoint(x10, 5, 1, 0),
                PointInside = ops.ContainsPoint(x10, 10.5, 0, 0),
                DistanceBody = ops.Distance(x10, 5, 4, 0),
                DistanceCap = ops.Distance(x10, 13, 4, 0),
                RayAlongAxis = ops.Ray(x10, new RayQuery(-5, 0, 0, 1, 0, 0)),
                RayAcrossBody = ops.Ray(x10, new RayQuery(5, -5, 0, 0, 1, 0)),
                RayTangentToBody = ops.Ray(x10, new RayQuery(5, -5, 1, 0, 1, 0)),
                RayFromSurface = ops.Ray(x10, new RayQuery(5, 1, 0, 0, 1, 0)),
                RayParallelOutsideBody = ops.Ray(x10, new RayQuery(-5, 1, 0, 1, 0, 0)),
                RayMisses = ops.Ray(x10, new RayQuery(5, -5, 1.001, 0, 1, 0)),
            };

            // Assert
            results.Should().BeEquivalentTo(new
            {
                ParallelTouching = false,
                ParallelCrossing = true,
                SkewTouching = false,
                SkewCrossing = true,
                CollinearGapTouching = false,
                EndToInterior = true,
                CrossingSegments = true,
                PointOnSurface = false,
                PointInside = true,
                DistanceBody = 3.0,
                DistanceCap = 4.0,
                RayAlongAxis = 4.0,
                RayAcrossBody = 4.0,
                RayTangentToBody = 5.0,
                RayFromSurface = 0.0,
                RayParallelOutsideBody = 5.0,
                RayMisses = double.PositiveInfinity,
            });
        }

        [Fact]
        public void NearlyParallelRays_HitTheBodyWhereTheSurfaceIs()
        {
            // Arrange: rays at angles down to 1e-12 rad from the axis enter the body far from the caps
            var cap = new Capsule(0, 0, 0, 1e9, 0, 0, 1);
            var ops = new CapsuleOps();
            var hits = new List<(double angle, double t, double surfaceDistance)>();

            // Act
            foreach (var angle in new[] { 1e-3, 1e-6, 1e-9, 1e-12 })
            {
                double dy = Math.Sin(angle), dx = Math.Cos(angle);
                double oy = -1 - 0.5e9 * angle; // reaches the surface y = -1 near x = 0.5e9
                double t = ops.Ray(cap, new RayQuery(0, oy, 0, dx, dy, 0));
                hits.Add((angle, t, ops.Distance(cap, t * dx, oy + t * dy, 0)));
            }

            // Assert
            // the quadratic is solved from the origin, so the error scales with the distance travelled, as for Sphere4.Ray
            hits.Should().OnlyContain(h => h.t < double.PositiveInfinity && Math.Abs(h.surfaceDistance) < 1e-12 * h.t);
        }

        [Fact]
        public void PairTests_AreSymmetricAndIgnoreInputOrder()
        {
            // Arrange: near-tangent pairs, where an asymmetric segment test would differ in the last bit
            var rng = new Random(51);
            var pairs = new List<(Capsule a, Capsule b)>();
            for (int i = 0; i < 2000; i++)
            {
                var a = RandomCapsules(1, rng.Next(), side: 1e4)[0];
                var b = RandomCapsules(1, rng.Next(), side: 1e4)[0];
                b.R = 1;
                a.R = 1;
                pairs.Add((a, b));
            }
            var ops = new CapsuleOps();
            var input = pairs.SelectMany(p => new[] { p.a, p.b }).ToArray();
            var reversed = Enumerable.Reverse(input).ToArray();

            // Act
            int asymmetric = pairs.Count(p => ops.Overlaps(p.a, p.b) != ops.Overlaps(p.b, p.a));
            var forward = PrimitiveHarness<Capsule, CapsuleOps>.BruteForce(input, Array.Empty<TestQuery>()).Pairs;
            var backward = PrimitiveHarness<Capsule, CapsuleOps>.BruteForce(reversed, Array.Empty<TestQuery>()).Pairs
                .Select(p => (input.Length - 1 - p.Item2, input.Length - 1 - p.Item1)).OrderBy(p => p).ToArray();

            // Assert
            asymmetric.Should().Be(0);
            backward.Should().Equal(forward);
        }

        [Fact]
        public void NonFiniteCapsules_BuildAndNeverMatch()
        {
            // Arrange
            var caps = RandomCapsules(300, 61);
            var poison = new[] { 3, 10, 20, 30 };
            caps[3] = new Capsule(double.NaN, 0, 0, 1, 1, 1, 10);
            caps[10] = new Capsule(0, 0, 0, 1, double.NaN, 1, 10);
            caps[20] = new Capsule(0, 0, 0, 1, 1, 1, double.NaN);
            caps[30] = new Capsule(double.PositiveInfinity, 0, 0, double.NegativeInfinity, 0, 0, 10);
            caps[40] = new Capsule(0, 0, 0, 1, 1, 1, double.PositiveInfinity);
            var queries = Queries(caps, 100, 62);
            var bvh = new FlatPrimitiveBvh<Capsule, CapsuleOps>();
            var tree = new DynamicPrimitiveTree<Capsule, CapsuleOps>(4, marginAbsolute: 1);

            // Act
            bvh.Build(caps);
            for (int i = 0; i < caps.Length; i++) tree.CreateProxy(caps[i], i);
            var actual = PrimitiveHarness<Capsule, CapsuleOps>.Run(bvh, queries);
            var dynamic = PrimitiveHarness<Capsule, CapsuleOps>.Run(tree, queries);
            var origin = PrimitiveHarness<Capsule, CapsuleOps>.Sphere(bvh, 0.5, 0.5, 0.5, 1);

            // Assert
            var expected = PrimitiveHarness<Capsule, CapsuleOps>.BruteForce(caps, queries);
            actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            dynamic.SphereHits.Should().BeEquivalentTo(expected.SphereHits, o => o.WithStrictOrdering());
            dynamic.PointHits.Should().BeEquivalentTo(expected.PointHits, o => o.WithStrictOrdering());
            dynamic.ClosestRay.Should().Equal(expected.ClosestRay);
            dynamic.Nearest.Should().Equal(expected.Nearest);
            dynamic.Pairs.Should().Equal(expected.Pairs);
            tree.Validate().Should().Be(caps.Length);
            origin.Should().Contain(40, "an infinite radius covers everything, as for spheres").And.NotContain(poison);
            actual.Pairs.Should().NotContain(p => poison.Contains(p.Item1) || poison.Contains(p.Item2));
        }

        [Fact]
        public void Capsule_IsUnmanaged64BytesAndDoesNotAllocate()
        {
            // Arrange
            var caps = RandomCapsules(3000, 71);
            var moved = caps.Select(c => new Capsule(c.AX + 1e5, c.AY, c.AZ, c.BX + 1e5, c.BY, c.BZ, c.R)).ToArray();

            // Act
            long allocated = PrimitiveHarness<Capsule, CapsuleOps>.AllocatedBytes(caps, moved);

            // Assert
            RuntimeHelpers.IsReferenceOrContainsReferences<Capsule>().Should().BeFalse();
            RuntimeHelpers.IsReferenceOrContainsReferences<CapsuleOps>().Should().BeFalse();
            Unsafe.SizeOf<Capsule>().Should().Be(64);
            allocated.Should().Be(0);
        }

        private static bool Bits(double a, double b) => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
    }
}
