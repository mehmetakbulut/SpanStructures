using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using FluentAssertions;
using SpanStructures;
using Xunit;

namespace SpanStructures.Tests
{
    public class AabbTests
    {
        internal static Aabb[] RandomBoxes(int n, int seed, double side = BvhTestData.Side, bool flats = true)
        {
            var rng = new Random(seed);
            var b = new Aabb[n];
            for (int i = 0; i < n; i++)
            {
                double x = (rng.NextDouble() - 0.5) * side, y = (rng.NextDouble() - 0.5) * side, z = (rng.NextDouble() - 0.5) * side;
                double hx = 100 + rng.NextDouble() * 20_000, hy = 100 + rng.NextDouble() * 20_000, hz = 100 + rng.NextDouble() * 20_000;
                if (flats && i % 7 == 3) hy = 0;
                b[i] = new Aabb(x - hx, y - hy, z - hz, x + hx, y + hy, z + hz);
            }
            return b;
        }

        /// <summary>Unit boxes on an integer grid: every query lands on faces, edges and exact ties.</summary>
        private static Aabb[] GridBoxes(int k)
        {
            var b = new List<Aabb>();
            for (int x = 0; x < k; x++)
                for (int y = 0; y < k; y++)
                    for (int z = 0; z < k; z++)
                        b.Add(new Aabb(2 * x, 2 * y, 2 * z, 2 * x + 1, 2 * y + 1, 2 * z + 1));
            return b.ToArray();
        }

        /// <summary>Queries whose point lies inside a box: the oracle's sphere stand-in is the box center with its smallest half extent.</summary>
        private static TestQuery[] Queries(Aabb[] boxes, int count, int seed, double minR = 0, double maxR = 1e5) =>
            BvhTestData.RandomQueries(boxes.Select(b => new Sphere4(0.5 * b.MinX + 0.5 * b.MaxX, 0.5 * b.MinY + 0.5 * b.MaxY, 0.5 * b.MinZ + 0.5 * b.MaxZ,
                Math.Min(b.MaxX - b.MinX, Math.Min(b.MaxY - b.MinY, b.MaxZ - b.MinZ)) * 0.5)).ToArray(), count, seed, minR, maxR);

        private static TestQuery[] GridQueries(int k, int count, int seed)
        {
            var rng = new Random(seed);
            var q = new TestQuery[count];
            var dirs = new[] { (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0), (Math.Sqrt(0.5), Math.Sqrt(0.5), 0.0) };
            for (int i = 0; i < count; i++)
            {
                double x = rng.Next(-1, 2 * k + 1) * 0.5, y = rng.Next(-1, 2 * k + 1) * 0.5, z = rng.Next(-1, 2 * k + 1) * 0.5;
                var (dx, dy, dz) = dirs[rng.Next(dirs.Length)];
                q[i] = new TestQuery(x, y, z, rng.Next(0, 5) * 0.5, x, y, z, dx, dy, dz);
            }
            return q;
        }

        private static Aabb Scale(Aabb b, double k) => new Aabb(b.MinX * k, b.MinY * k, b.MinZ * k, b.MaxX * k, b.MaxY * k, b.MaxZ * k);

        [Theory]
        [InlineData(1, 1)]
        [InlineData(37, 4)]
        [InlineData(2000, 1)]
        [InlineData(2000, 4)]
        [InlineData(2000, 16)]
        public void FlatBvh_RandomBoxes_MatchesBruteForce(int n, int leafSize)
        {
            // Arrange
            var boxes = RandomBoxes(n, n + leafSize);
            var queries = Queries(boxes, 200, 7, minR: -2e4);
            var bvh = new FlatPrimitiveBvh<Aabb, AabbOps> { LeafSize = leafSize };

            // Act
            bvh.Build(boxes);
            var actual = PrimitiveHarness<Aabb, AabbOps>.Run(bvh, queries);

            // Assert
            actual.Should().BeEquivalentTo(PrimitiveHarness<Aabb, AabbOps>.BruteForce(boxes, queries), o => o.WithStrictOrdering());
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void FlatBvh_GridTies_ResolveToLowestIndexLikeBruteForce(int leafSize)
        {
            // Arrange: distances and ray entries tie exactly, and sqrt rounding makes a box's distance and its node's differ by an ulp
            var boxes = GridBoxes(6);
            var shuffled = boxes.OrderBy(b => (b.MinX * 7 + b.MinY * 13 + b.MinZ * 3) % 11).ToArray();
            var queries = GridQueries(6, 400, 3);
            var bvh = new FlatPrimitiveBvh<Aabb, AabbOps> { LeafSize = leafSize };

            // Act
            bvh.Build(shuffled);
            var actual = PrimitiveHarness<Aabb, AabbOps>.Run(bvh, queries);

            // Assert
            actual.Should().BeEquivalentTo(PrimitiveHarness<Aabb, AabbOps>.BruteForce(shuffled, queries), o => o.WithStrictOrdering());
        }

        [Fact]
        public void FlatBvh_RefitAndRebuildUnderMotion_MatchesBruteForce()
        {
            // Arrange
            var boxes = RandomBoxes(1500, 5);
            var rng = new Random(6);
            var velocity = Enumerable.Range(0, boxes.Length).Select(_ => (rng.NextDouble() - 0.5) * 4e4).ToArray();
            var bvh = new FlatPrimitiveBvh<Aabb, AabbOps>();
            bvh.Build(boxes);
            var checkpoints = new List<(Aabb[] boxes, TestQuery[] queries, QueryResults actual)>();

            // Act
            for (int tick = 0; tick < 40; tick++)
            {
                for (int i = 0; i < boxes.Length; i++)
                {
                    boxes[i].MinX += velocity[i]; boxes[i].MaxX += velocity[i];
                    bvh.Set(i, boxes[i]);
                }
                bvh.RefitOrRebuild();
                if (tick % 20 == 19)
                {
                    var snapshot = (Aabb[])boxes.Clone();
                    var queries = Queries(snapshot, 100, tick);
                    checkpoints.Add((snapshot, queries, PrimitiveHarness<Aabb, AabbOps>.Run(bvh, queries)));
                }
            }

            // Assert
            bvh.Rebuilds.Should().BeGreaterThan(1);
            foreach (var (snapshot, queries, actual) in checkpoints)
                actual.Should().BeEquivalentTo(PrimitiveHarness<Aabb, AabbOps>.BruteForce(snapshot, queries), o => o.WithStrictOrdering());
        }

        [Fact]
        public void DynamicTree_RandomCreateMoveDestroy_StaysValidAndMatchesBruteForce()
        {
            // Arrange
            var rng = new Random(11);
            var tree = new DynamicPrimitiveTree<Aabb, AabbOps>(4, marginAbsolute: 2_000, marginRelative: 0.25);
            var live = new Dictionary<int, (int proxy, Aabb box)>();
            var checkpoints = new List<(int validLeaves, int liveCount, Aabb[] boxes, List<int> ids, TestQuery[] queries, QueryResults actual)>();
            int nextId = 0;

            // Act
            for (int step = 0; step < 4000; step++)
            {
                int op = rng.Next(10);
                if (op < 4 || live.Count < 10)
                {
                    var b = RandomBoxes(1, rng.Next())[0];
                    live[nextId] = (tree.CreateProxy(b, nextId), b);
                    nextId++;
                }
                else if (op < 8)
                {
                    var key = live.Keys.ElementAt(rng.Next(live.Count));
                    var (proxy, b) = live[key];
                    double dx = (rng.NextDouble() - 0.5) * 3e4;
                    b.MinX += dx; b.MaxX += dx;
                    tree.MoveProxy(proxy, b);
                    live[key] = (proxy, b);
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
                    var boxes = ids.Select(k => live[k].box).ToArray();
                    var queries = Queries(boxes, 50, step);
                    checkpoints.Add((tree.Validate(), live.Count, boxes, ids, queries, PrimitiveHarness<Aabb, AabbOps>.Run(tree, queries)));
                }
            }

            // Assert
            foreach (var c in checkpoints)
            {
                c.validLeaves.Should().Be(c.liveCount);
                var expected = PrimitiveHarness<Aabb, AabbOps>.BruteForce(c.boxes, c.queries, ids: c.ids);
                c.actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            }
        }

        [Fact]
        public void AabbOps_FollowsPrimitiveContract()
        {
            // Arrange: random boxes with flat ones, plus grid boxes and queries that sit on faces and edges
            var boxes = RandomBoxes(120, 21).Concat(GridBoxes(3)).ToArray();
            var queries = Queries(boxes, 50, 22, minR: -2e4).Concat(GridQueries(3, 50, 23)).ToArray();

            // Act
            var errors = PrimitiveHarness<Aabb, AabbOps>.CheckContract(boxes, queries, 1e-6, Scale);

            // Assert
            errors.Should().BeEmpty();
        }

        [Fact]
        public void Predicates_BoundaryCases_FollowOpenOverlapAndClosedRays()
        {
            // Arrange
            var a = new Aabb(0, 0, 0, 2, 2, 2);
            var touching = new Aabb(2, 0, 0, 4, 2, 2);
            var flat = new Aabb(-1, 1, -1, 3, 1, 3);
            var coplanarFlat = new Aabb(0, 1, 0, 1, 1, 1);
            var ops = new AabbOps();

            // Act
            var results = new
            {
                Touching = ops.Overlaps(a, touching),
                FlatThroughBox = ops.Overlaps(a, flat),
                CoplanarFlats = ops.Overlaps(flat, coplanarFlat),
                PointOnFace = ops.ContainsPoint(a, 2, 1, 1),
                PointInside = ops.ContainsPoint(a, 1, 1, 1),
                FlatContainsPoint = ops.ContainsPoint(flat, 0, 1, 0),
                SphereTouchingFace = ops.OverlapsSphere(a, 3, 1, 1, 1),
                SphereCrossingFace = ops.OverlapsSphere(a, 3, 1, 1, 1.5),
                NegativeRadiusDeepInside = ops.OverlapsSphere(a, 1, 1, 1, -0.5),
                NegativeRadiusNearFace = ops.OverlapsSphere(a, 1.8, 1, 1, -0.5),
                DistanceInside = ops.Distance(a, 1, 1, 0.5),
                DistanceCorner = ops.Distance(a, 5, 6, 2),
                RayAlongFace = ops.Ray(a, new RayQuery(-3, 2, 1, 1, 0, 0)),
                RayFromInside = ops.Ray(a, new RayQuery(1, 1, 1, 0, 0, 1)),
                RayAway = ops.Ray(a, new RayQuery(3, 1, 1, 1, 0, 0)),
                RayHitsFlat = ops.Ray(flat, new RayQuery(0, 5, 0, 0, -1, 0)),
            };

            // Assert
            results.Should().BeEquivalentTo(new
            {
                Touching = false,
                FlatThroughBox = true,
                CoplanarFlats = false,
                PointOnFace = false,
                PointInside = true,
                FlatContainsPoint = false,
                SphereTouchingFace = false,
                SphereCrossingFace = true,
                NegativeRadiusDeepInside = true,
                NegativeRadiusNearFace = false,
                DistanceInside = -0.5,
                DistanceCorner = 5.0,
                RayAlongFace = 3.0,
                RayFromInside = 0.0,
                RayAway = double.PositiveInfinity,
                RayHitsFlat = 4.0,
            });
        }

        [Fact]
        public void InvalidAndNonFiniteBoxes_BuildAndNeverMatch()
        {
            // Arrange
            var boxes = RandomBoxes(300, 31);
            var poison = new[] { 3, 10, 20, 30, 40 };
            boxes[3] = new Aabb(5, 0, 0, -5, 1, 1);                      // inverted
            boxes[10] = new Aabb(double.NaN, 0, 0, 1, 1, 1);
            boxes[20] = new Aabb(0, 0, 0, 1, double.NaN, 1);
            boxes[30] = new Aabb(0, 0, 0, double.PositiveInfinity, 1, double.NaN);
            boxes[40] = new Aabb(1, 1, 1, 0, 0, 0);
            boxes[50] = new Aabb(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity, double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            var queries = Queries(boxes, 100, 32);
            var bvh = new FlatPrimitiveBvh<Aabb, AabbOps>();
            var tree = new DynamicPrimitiveTree<Aabb, AabbOps>(4, marginAbsolute: 1, marginRelative: 0.25);

            // Act
            bvh.Build(boxes);
            for (int i = 0; i < boxes.Length; i++) tree.CreateProxy(boxes[i], i);
            var actual = PrimitiveHarness<Aabb, AabbOps>.Run(bvh, queries);
            var dynamic = PrimitiveHarness<Aabb, AabbOps>.Run(tree, queries);
            var origin = PrimitiveHarness<Aabb, AabbOps>.Sphere(bvh, 0.5, 0.5, 0.5, 1);
            bool rebuilt = bvh.RefitOrRebuild();

            // Assert
            var expected = PrimitiveHarness<Aabb, AabbOps>.BruteForce(boxes, queries);
            actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            dynamic.SphereHits.Should().BeEquivalentTo(expected.SphereHits, o => o.WithStrictOrdering());
            dynamic.PointHits.Should().BeEquivalentTo(expected.PointHits, o => o.WithStrictOrdering());
            dynamic.ClosestRay.Should().Equal(expected.ClosestRay);
            dynamic.Nearest.Should().Equal(expected.Nearest);
            dynamic.Pairs.Should().Equal(expected.Pairs);
            tree.Validate().Should().Be(boxes.Length);
            origin.Should().Contain(50, "an infinite box covers everything").And.NotContain(poison);
            actual.Nearest.Should().NotContain(poison);
            actual.Pairs.Should().NotContain(p => poison.Contains(p.Item1) || poison.Contains(p.Item2));
            rebuilt.Should().BeFalse();
        }

        [Theory]
        [InlineData(0, 0.1)]
        [InlineData(1, 0.25)]
        [InlineData(double.PositiveInfinity, 0)]
        public void DynamicTree_BoxesWithBoundsAtInfinity_DoNotHideOtherProxies(double marginAbsolute, double marginRelative)
        {
            // Arrange: valid boxes whose margin is infinite or inf - inf, so that a bound at infinity minus the margin is NaN
            const double inf = double.PositiveInfinity;
            var boxes = RandomBoxes(300, 33);
            boxes[5] = new Aabb(inf, 0, 0, inf, inf, 1);
            boxes[15] = new Aabb(-inf, -inf, 0, -inf, 5, 1);
            boxes[25] = new Aabb(0, inf, -inf, 1, inf, inf);
            boxes[35] = new Aabb(-inf, -inf, -inf, inf, inf, inf);
            boxes[45] = new Aabb(0, 0, 0, inf, 1, 1);
            var queries = Queries(boxes, 100, 34);
            var ops = new AabbOps();
            var tree = new DynamicPrimitiveTree<Aabb, AabbOps>(4, marginAbsolute, marginRelative);
            var fat = new List<Box3>();

            // Act
            for (int i = 0; i < boxes.Length; i++)
            {
                tree.CreateProxy(boxes[i], i);
                fat.Add(ops.FatBounds(boxes[i], marginAbsolute, marginRelative));
            }
            int leaves = tree.Validate();
            var dynamic = PrimitiveHarness<Aabb, AabbOps>.Run(tree, queries);

            // Assert
            var expected = PrimitiveHarness<Aabb, AabbOps>.BruteForce(boxes, queries);
            leaves.Should().Be(boxes.Length, "a NaN in a node box fails the validation");
            for (int i = 0; i < boxes.Length; i++)
            {
                Box3 f = fat[i];
                new[] { f.MinX, f.MinY, f.MinZ, f.MaxX, f.MaxY, f.MaxZ }.Should().NotContain(double.NaN, "box {0}", i);
                f.Contains(ops.Bounds(boxes[i])).Should().BeTrue("box {0}", i);
            }
            dynamic.SphereHits.Should().BeEquivalentTo(expected.SphereHits, o => o.WithStrictOrdering());
            dynamic.PointHits.Should().BeEquivalentTo(expected.PointHits, o => o.WithStrictOrdering());
            dynamic.ClosestRay.Should().Equal(expected.ClosestRay);
            expected.SphereHits.Sum(h => h.Length).Should().BeGreaterThan(100);
        }

        [Fact]
        public void Aabb_IsUnmanagedAndDoesNotAllocate()
        {
            // Arrange
            var boxes = RandomBoxes(3000, 41);
            var moved = boxes.Select(b => new Aabb(b.MinX + 1e5, b.MinY, b.MinZ, b.MaxX + 1e5, b.MaxY, b.MaxZ)).ToArray();

            // Act
            long allocated = PrimitiveHarness<Aabb, AabbOps>.AllocatedBytes(boxes, moved);

            // Assert
            RuntimeHelpers.IsReferenceOrContainsReferences<Aabb>().Should().BeFalse();
            RuntimeHelpers.IsReferenceOrContainsReferences<AabbOps>().Should().BeFalse();
            Unsafe.SizeOf<Aabb>().Should().Be(48);
            allocated.Should().Be(0);
        }
    }
}
