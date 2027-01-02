using System;
using System.Collections.Generic;
using System.Linq;
using FluentAssertions;
using SpanStructures;
using Xunit;
using ShapeOps = SpanStructures.ShapeOps<SpanStructures.Shape, SpanStructures.ShapeLayout>;

namespace SpanStructures.Tests
{
    /// <summary>Nearest with a distance limit and NearestK on both trees, against a sort of every primitive by distance and index.</summary>
    public class NearestTests
    {
        /// <summary>Limits a query can meet: none, far, near, on a surface, inside only, and NaN.</summary>
        internal static readonly double[] Limits = { double.PositiveInfinity, 2e5, 3e4, 0, -500, double.NaN, double.NegativeInfinity };

        /// <summary>Points across the scene and at centroids, which are inside or on their primitive.</summary>
        internal static (double x, double y, double z)[] Points<T, TOps>(T[] prims, int count, int seed, double side)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var rng = new Random(seed);
            var ops = new TOps();
            var p = new (double, double, double)[count];
            for (int i = 0; i < count; i++)
            {
                if (i % 3 == 0 && prims.Length > 0) { ops.Centroid(prims[rng.Next(prims.Length)], out double x, out double y, out double z); p[i] = (x, y, z); }
                else p[i] = ((rng.NextDouble() - 0.5) * side, (rng.NextDouble() - 0.5) * side, (rng.NextDouble() - 0.5) * side);
            }
            return p;
        }

        private static void FlatMatchesBruteForce<T, TOps>(T[] prims, int leafSize, double side)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            // Arrange
            var bvh = new FlatPrimitiveBvh<T, TOps> { LeafSize = leafSize };
            var points = Points<T, TOps>(prims, 60, prims.Length + leafSize, side);
            var actual = new List<(int, double)[]>();
            var expected = new List<(int, double)[]>();
            var single = new List<(int, double)>();
            var expectedSingle = new List<(int, double)>();

            // Act
            bvh.Build(prims);
            foreach (var (x, y, z) in points)
                foreach (double limit in Limits)
                {
                    foreach (int k in new[] { 1, 5, 33, prims.Length + 3 })
                    {
                        actual.Add(PrimitiveHarness<T, TOps>.NearestK(bvh, x, y, z, k, limit));
                        expected.Add(PrimitiveHarness<T, TOps>.BruteForceNearestK(prims, x, y, z, k, limit));
                    }
                    int index = bvh.Nearest(x, y, z, limit, out double distance);
                    single.Add((index, distance));
                    var first = PrimitiveHarness<T, TOps>.BruteForceNearestK(prims, x, y, z, 1, limit);
                    expectedSingle.Add(first.Length == 0 ? (-1, double.PositiveInfinity) : first[0]);
                }

            // Assert
            actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            single.Should().Equal(expectedSingle);
            if (prims.Length >= 100) actual.Count(h => h.Length >= 5).Should().BeGreaterThan(points.Length, "limited queries must find something");
        }

        [Theory]
        [InlineData(1, 1)]
        [InlineData(37, 4)]
        [InlineData(1500, 1)]
        [InlineData(1500, 4)]
        [InlineData(1500, 16)]
        public void FlatNearest_RandomSpheres_MatchesBruteForce(int n, int leafSize)
        {
            var spheres = BvhTestData.RandomSpheres(n, n + leafSize);
            if (n > 40)
            {
                spheres[7] = new Sphere4(double.NaN, 0, 0, 100);
                spheres[17] = new Sphere4(0, 0, 0, double.PositiveInfinity);
                spheres[27] = new Sphere4(3, 4, 5, double.NaN);
                spheres[28] = new Sphere4(1e5, 0, 0, -3000);
                for (int i = 40; i < 60; i++) spheres[i] = new Sphere4(1000 * (i % 4), 0, 0, 500); // coincident and tied
            }
            FlatMatchesBruteForce<Sphere4, SphereOps>(spheres, leafSize, BvhTestData.Side);
        }

        [Theory]
        [InlineData(37, 4)]
        [InlineData(1500, 1)]
        [InlineData(1500, 4)]
        public void FlatNearest_RandomBoxes_MatchesBruteForce(int n, int leafSize) =>
            FlatMatchesBruteForce<Aabb, AabbOps>(AabbTests.RandomBoxes(n, n + leafSize), leafSize, BvhTestData.Side);

        [Theory]
        [InlineData(37, 4)]
        [InlineData(1500, 1)]
        [InlineData(1500, 4)]
        public void FlatNearest_RandomCapsules_MatchesBruteForce(int n, int leafSize) =>
            FlatMatchesBruteForce<Capsule, CapsuleOps>(CapsuleTests.RandomCapsules(n, n + leafSize), leafSize, BvhTestData.Side);

        [Theory]
        [InlineData(37, 4)]
        [InlineData(1500, 1)]
        [InlineData(1500, 4)]
        public void FlatNearest_RandomTriangles_MatchesBruteForce(int n, int leafSize) =>
            FlatMatchesBruteForce<Triangle, TriangleOps>(TriangleTests.RandomTriangles(n, n + leafSize), leafSize, BvhTestData.Side);

        [Theory]
        [InlineData(37, 4)]
        [InlineData(1500, 1)]
        [InlineData(1500, 4)]
        public void FlatNearest_RandomShapes_MatchesBruteForce(int n, int leafSize) =>
            FlatMatchesBruteForce<Shape, ShapeOps>(ShapeTests.RandomShapes(n, n + leafSize, BvhTestData.Side), leafSize, BvhTestData.Side);

        /// <summary>
        /// A dynamic tree after creating, moving and destroying proxies, with user data that is not the proxy id, against
        /// the brute-force oracle over the live primitives.
        /// </summary>
        private static void DynamicMatchesBruteForce<T, TOps>(T[] prims, T[] replacements, double side)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            // Arrange
            var tree = new DynamicPrimitiveTree<T, TOps>(4, marginAbsolute: 500, marginRelative: 0.1);
            var proxies = new int[prims.Length];
            var live = new List<T>();
            var ids = new List<int>();
            var actual = new List<(int, double)[]>();
            var expected = new List<(int, double)[]>();
            var single = new List<(int, double)>();
            var expectedSingle = new List<(int, double)>();
            var unlimited = new List<int>();
            var expectedUnlimited = new List<int>();

            // Act
            for (int i = 0; i < prims.Length; i++) proxies[i] = tree.CreateProxy(prims[i], 3 * i + 1);
            for (int i = 0; i < prims.Length; i++)
            {
                if (i % 5 == 0) { tree.DestroyProxy(proxies[i]); continue; }
                T current = prims[i];
                if (i % 3 == 0) { current = replacements[i]; tree.MoveProxy(proxies[i], current); }
                live.Add(current);
                ids.Add(3 * i + 1);
            }
            var liveArray = live.ToArray();
            foreach (var (x, y, z) in Points<T, TOps>(liveArray, 60, prims.Length, side))
            {
                foreach (double limit in Limits)
                {
                    foreach (int k in new[] { 1, 5, 33, prims.Length + 3 })
                    {
                        actual.Add(PrimitiveHarness<T, TOps>.NearestK(tree, x, y, z, k, limit));
                        expected.Add(PrimitiveHarness<T, TOps>.BruteForceNearestK(liveArray, x, y, z, k, limit, ids));
                    }
                    int userData = tree.Nearest(x, y, z, limit, out double distance);
                    single.Add((userData, distance));
                    var first = PrimitiveHarness<T, TOps>.BruteForceNearestK(liveArray, x, y, z, 1, limit, ids);
                    expectedSingle.Add(first.Length == 0 ? (-1, double.PositiveInfinity) : first[0]);
                }
                unlimited.Add(tree.Nearest(x, y, z, out _));
                var nearest = PrimitiveHarness<T, TOps>.BruteForceNearestK(liveArray, x, y, z, 1, double.PositiveInfinity, ids);
                expectedUnlimited.Add(nearest.Length == 0 ? -1 : nearest[0].Item1);
            }

            // Assert
            tree.Validate().Should().Be(live.Count);
            actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            single.Should().Equal(expectedSingle);
            unlimited.Should().Equal(expectedUnlimited);
            actual.Count(h => h.Length >= 5).Should().BeGreaterThan(60, "limited queries must find something");
        }

        [Fact]
        public void DynamicNearest_RandomSpheres_MatchesBruteForce()
        {
            var spheres = BvhTestData.RandomSpheres(1200, 71);
            spheres[7] = new Sphere4(double.NaN, 0, 0, 100);
            spheres[17] = new Sphere4(0, 0, 0, double.PositiveInfinity);
            spheres[28] = new Sphere4(1e5, 0, 0, -3000);
            for (int i = 40; i < 60; i++) spheres[i] = new Sphere4(1000 * (i % 4), 0, 0, 500); // coincident and tied
            DynamicMatchesBruteForce<Sphere4, SphereOps>(spheres, BvhTestData.RandomSpheres(1200, 72), BvhTestData.Side);
        }

        [Fact]
        public void DynamicNearest_RandomBoxes_MatchesBruteForce() =>
            DynamicMatchesBruteForce<Aabb, AabbOps>(AabbTests.RandomBoxes(1200, 73), AabbTests.RandomBoxes(1200, 74), BvhTestData.Side);

        [Fact]
        public void DynamicNearest_RandomCapsules_MatchesBruteForce() =>
            DynamicMatchesBruteForce<Capsule, CapsuleOps>(CapsuleTests.RandomCapsules(1200, 75), CapsuleTests.RandomCapsules(1200, 76), BvhTestData.Side);

        [Fact]
        public void DynamicNearest_RandomTriangles_MatchesBruteForce() =>
            DynamicMatchesBruteForce<Triangle, TriangleOps>(TriangleTests.RandomTriangles(1200, 77), TriangleTests.RandomTriangles(1200, 78), BvhTestData.Side);

        [Fact]
        public void DynamicNearest_RandomShapes_MatchesBruteForce() =>
            DynamicMatchesBruteForce<Shape, ShapeOps>(ShapeTests.RandomShapes(1200, 79, BvhTestData.Side), ShapeTests.RandomShapes(1200, 80, BvhTestData.Side), BvhTestData.Side);

        [Fact]
        public void DynamicNearest_TiesGoToLowestUserData_AndNegativeUserDataIsReported()
        {
            // Arrange: three coincident spheres created in an order that differs from their user data, and one far away
            var tree = new DynamicSphereTree(4, marginAbsolute: 1);
            var same = new Sphere4(0, 0, 0, 50);
            tree.CreateProxy(same, 9);
            tree.CreateProxy(new Sphere4(5000, 0, 0, 10), 1);
            tree.CreateProxy(same, -4);
            tree.CreateProxy(same, 6);
            var hits = new BvhHit[3];

            // Act
            int nearest = tree.Nearest(100, 0, 0, out double distance);
            int count = tree.NearestK(100, 0, 0, hits);
            int two = tree.NearestK(100, 0, 0, hits.AsSpan(0, 2), 50);

            // Assert
            nearest.Should().Be(-4);
            distance.Should().Be(50);
            count.Should().Be(3);
            hits.Select(h => h.Index).Should().Equal(-4, 6, 9);
            two.Should().Be(2);
        }

        [Fact]
        public void DynamicNearest_EmptyTreeShortSpansAndStaticOverloads()
        {
            // Arrange
            var state = default(DynamicTreeState);
            var nodes = new DynamicTreeNode[16];
            var spheres = new Sphere4[16];
            DynamicTree.Initialize(ref state, nodes);
            var hits = new BvhHit[4];
            var pairs = new CountVisitor();

            // Act
            int emptyNearest = DynamicTree.Nearest(state, nodes, spheres, 0, 0, 0, out double emptyDistance);
            int emptyCount = DynamicTree.NearestK(state, nodes, spheres, 0, 0, 0, hits);
            DynamicTree.ForEachOverlappingPair(state, nodes, spheres, ref pairs);
            int emptyPairs = pairs.Count;
            DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(10, 0, 0, 1), 7);
            int onlyPairs = Pairs(state, nodes, spheres);
            DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(11, 0, 0, 1), 8);
            DynamicTree.CreateProxy(ref state, nodes, spheres, new Sphere4(40, 0, 0, 1), 9);
            int nearest = DynamicTree.Nearest(state, nodes, spheres, 0, 0, 0, out double distance);
            int limited = DynamicTree.Nearest(state, nodes, spheres, 0, 0, 0, 8.5, out _);
            int count = DynamicTree.NearestK(state, nodes, spheres, 0, 0, 0, hits, 10);
            int shortNodes = DynamicTree.Nearest(state, nodes.AsSpan(0, 8), spheres, 0, 0, 0, out _);
            int shortPrims = DynamicTree.NearestK(state, nodes, spheres.AsSpan(0, 8), 0, 0, 0, hits);
            int shortPairs = Pairs(state, nodes.AsSpan(0, 8), spheres);

            // Assert
            emptyNearest.Should().Be(-1);
            emptyDistance.Should().Be(double.PositiveInfinity);
            emptyCount.Should().Be(0);
            emptyPairs.Should().Be(0);
            onlyPairs.Should().Be(0, "a single proxy is the root and has no partner");
            nearest.Should().Be(7);
            distance.Should().Be(9);
            limited.Should().Be(-1);
            count.Should().Be(2);
            hits.Take(2).Select(h => (h.Index, h.Distance)).Should().Equal((7, 9.0), (8, 10.0));
            Pairs(state, nodes, spheres).Should().Be(1);
            shortNodes.Should().Be(-1, "storage shorter than the capacity is not read");
            shortPrims.Should().Be(0);
            shortPairs.Should().Be(0);
        }

        private static int Pairs(in DynamicTreeState state, ReadOnlySpan<DynamicTreeNode> nodes, ReadOnlySpan<Sphere4> spheres)
        {
            var pairs = new CountVisitor();
            DynamicTree.ForEachOverlappingPair(state, nodes, spheres, ref pairs);
            return pairs.Count;
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void NearestK_EquallyFarPrimitives_AreTakenAndOrderedByIndex(int leafSize)
        {
            // Arrange: unit boxes on a grid, so a query at a grid point has many boxes at each distance
            var boxes = new List<Aabb>();
            for (int x = 0; x < 4; x++)
                for (int y = 0; y < 4; y++)
                    for (int z = 0; z < 4; z++)
                        boxes.Add(new Aabb(2 * x, 2 * y, 2 * z, 2 * x + 1, 2 * y + 1, 2 * z + 1));
            var rng = new Random(5);
            var shuffled = boxes.OrderBy(_ => rng.Next()).ToArray();
            var bvh = new FlatPrimitiveBvh<Aabb, AabbOps> { LeafSize = leafSize };
            var actual = new List<(int, double)[]>();
            var expected = new List<(int, double)[]>();

            // Act
            bvh.Build(shuffled);
            for (int q = 0; q < 200; q++)
            {
                double x = rng.Next(-1, 9) * 0.5, y = rng.Next(-1, 9) * 0.5, z = rng.Next(-1, 9) * 0.5, limit = rng.Next(0, 6) * 0.5;
                int k = rng.Next(1, 12);
                actual.Add(PrimitiveHarness<Aabb, AabbOps>.NearestK(bvh, x, y, z, k, limit));
                expected.Add(PrimitiveHarness<Aabb, AabbOps>.BruteForceNearestK(shuffled, x, y, z, k, limit));
            }

            // Assert
            actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            actual.Should().Contain(h => h.Length > 1 && h[h.Length - 1].Item2 == h[h.Length - 2].Item2, "the scene must produce ties");
        }

        [Fact]
        public void NearestK_ResultDoesNotDependOnInputOrder()
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(800, 3);
            for (int i = 100; i < 140; i++) spheres[i] = new Sphere4(1000 * (i % 4), 0, 0, 500);
            var order = Enumerable.Range(0, spheres.Length).OrderBy(i => (i * 7919) % spheres.Length).ToArray();
            var forward = new FlatSphereBvh();
            var permuted = new FlatSphereBvh { LeafSize = 2 };
            var hits = new BvhHit[12];
            var a = new List<double>();
            var b = new List<double>();

            // Act
            forward.Build(spheres);
            permuted.Build(order.Select(i => spheres[i]).ToArray());
            foreach (var (x, y, z) in Points<Sphere4, SphereOps>(spheres, 100, 4, BvhTestData.Side))
            {
                int n = forward.NearestK(x, y, z, hits, 2e5);
                for (int i = 0; i < n; i++) a.Add(hits[i].Distance);
                n = permuted.NearestK(x, y, z, hits, 2e5);
                for (int i = 0; i < n; i++) b.Add(hits[i].Distance);
            }

            // Assert: indices differ between the two inputs, the distances cannot
            a.Should().Equal(b);
            a.Should().NotBeEmpty();
        }

        [Fact]
        public void Nearest_LimitIsClosed_AndNothingBeyondItIsFound()
        {
            // Arrange: surfaces at 9, 19 and 29 from the origin
            var bvh = new FlatSphereBvh();
            bvh.Build(new[] { new Sphere4(30, 0, 0, 1), new Sphere4(10, 0, 0, 1), new Sphere4(0, 20, 0, 1) });
            var hits = new BvhHit[2];

            // Act
            int at = bvh.Nearest(0, 0, 0, 9, out double atDistance);
            int below = bvh.Nearest(0, 0, 0, 8.999, out double belowDistance);
            int countAt = bvh.NearestK(0, 0, 0, hits, 19);
            var withinNineteen = hits.Take(countAt).Select(h => (h.Index, h.Distance)).ToArray();
            int countBelow = bvh.NearestK(0, 0, 0, hits, 18.999);
            int inside = bvh.Nearest(10, 0, 0, -1, out double insideDistance);
            int notDeepEnough = bvh.Nearest(10, 0, 0, -1.001, out _);
            int unlimited = bvh.Nearest(0, 0, 0, out double unlimitedDistance);

            // Assert
            at.Should().Be(1);
            atDistance.Should().Be(9);
            below.Should().Be(-1);
            belowDistance.Should().Be(double.PositiveInfinity);
            withinNineteen.Should().Equal((1, 9.0), (2, 19.0));
            countBelow.Should().Be(1);
            inside.Should().Be(1, "the center is 1 inside the surface");
            insideDistance.Should().Be(-1);
            notDeepEnough.Should().Be(-1);
            unlimited.Should().Be(1);
            unlimitedDistance.Should().Be(9);
        }

        [Fact]
        public void Nearest_LimitEqualToAComputedDistance_FindsThePrimitive()
        {
            // Arrange: distances that are small next to the coordinates, where the box and the distance round differently
            var touching = new FlatSphereBvh();
            touching.Build(new[] { new Sphere4(-4.5, 0, 0, 2.8) });
            var near = new FlatSphereBvh();
            near.Build(new[] { new Sphere4(995.4800796441175, 1000, 1000, 1.3609388169650636) });
            var hits = new BvhHit[1];

            // Act
            int onSurface = touching.Nearest(-1.7, 0, 0, 0, out double onSurfaceDistance);
            int unlimited = near.Nearest(996.8890874687996, 1000, 1000, out double d);
            int limited = near.Nearest(996.8890874687996, 1000, 1000, d, out double limitedDistance);
            int count = near.NearestK(996.8890874687996, 1000, 1000, hits, d);

            // Assert
            onSurface.Should().Be(0);
            onSurfaceDistance.Should().Be(0);
            unlimited.Should().Be(0);
            limited.Should().Be(0);
            limitedDistance.Should().Be(d);
            count.Should().Be(1);
        }

        [Theory]
        [InlineData(0, false)]
        [InlineData(1e3, false)]
        [InlineData(1e6, false)]
        [InlineData(1e3, true)]
        public void Nearest_NextToSurfacesFarFromTheOrigin_MatchesBruteForce(double offset, bool withInfinite)
        {
            // Arrange: twins tie exactly; a point just off a surface along an axis is where a tight box rounds away
            var rng = new Random(71);
            var spheres = new List<Sphere4>();
            for (int i = 0; i < 150; i++)
            {
                var s = new Sphere4(offset + rng.NextDouble() * 40, offset + rng.NextDouble() * 40, offset + rng.NextDouble() * 40, 0.1 + rng.NextDouble() * 2);
                spheres.Add(s);
                if (i % 5 == 0) spheres.Add(s);
            }
            if (withInfinite) spheres.Add(new Sphere4(0, 0, 0, double.PositiveInfinity));
            var prims = spheres.ToArray();
            var bvh = new FlatSphereBvh();
            bvh.Build(prims);
            // margin 0 gives every proxy a leaf box as tight as its sphere; created last first, so a twin with the higher id is met first
            var tree = new DynamicSphereTree(4);
            for (int i = prims.Length - 1; i >= 0; i--) tree.CreateProxy(prims[i], i);
            var actual = new List<(int, double)[]>();
            var expected = new List<(int, double)[]>();
            int ties = 0;

            // Act
            for (int q = 0; q < 3000; q++)
            {
                var s = prims[rng.Next(150)];
                double gap = Math.Pow(10, -rng.Next(13));
                double x = s.X + (q % 4 == 0 ? s.R + gap : 0), y = s.Y + (q % 4 == 1 ? s.R + gap : 0), z = s.Z + (q % 4 == 2 ? -s.R - gap : 0);
                if (q % 4 == 3) x += s.R;
                var nearest = PrimitiveHarness<Sphere4, SphereOps>.BruteForceNearestK(prims, x, y, z, 3, double.PositiveInfinity);
                int first = withInfinite ? 1 : 0;
                double limit = nearest[first].Item2;
                if (nearest[first].Item2 == nearest[first + 1].Item2) ties++;
                foreach (int k in new[] { 1, 2, 3, 6 })
                {
                    actual.Add(PrimitiveHarness<Sphere4, SphereOps>.NearestK(bvh, x, y, z, k, limit));
                    expected.Add(PrimitiveHarness<Sphere4, SphereOps>.BruteForceNearestK(prims, x, y, z, k, limit));
                    actual.Add(PrimitiveHarness<Sphere4, SphereOps>.NearestK(bvh, x, y, z, k, double.PositiveInfinity));
                    expected.Add(PrimitiveHarness<Sphere4, SphereOps>.BruteForceNearestK(prims, x, y, z, k, double.PositiveInfinity));
                    actual.Add(PrimitiveHarness<Sphere4, SphereOps>.NearestK(tree, x, y, z, k, limit));
                    expected.Add(PrimitiveHarness<Sphere4, SphereOps>.BruteForceNearestK(prims, x, y, z, k, limit));
                    actual.Add(PrimitiveHarness<Sphere4, SphereOps>.NearestK(tree, x, y, z, k, double.PositiveInfinity));
                    expected.Add(PrimitiveHarness<Sphere4, SphereOps>.BruteForceNearestK(prims, x, y, z, k, double.PositiveInfinity));
                }
                var one = PrimitiveHarness<Sphere4, SphereOps>.BruteForceNearestK(prims, x, y, z, 1, limit);
                int index = bvh.Nearest(x, y, z, limit, out double distance);
                actual.Add(new[] { (index, distance) });
                expected.Add(one);
                index = tree.Nearest(x, y, z, limit, out distance);
                actual.Add(new[] { (index, distance) });
                expected.Add(one);
                index = tree.Nearest(x, y, z, out distance);
                actual.Add(new[] { (index, distance) });
                expected.Add(PrimitiveHarness<Sphere4, SphereOps>.BruteForceNearestK(prims, x, y, z, 1, double.PositiveInfinity));
            }

            // Assert
            for (int i = 0; i < expected.Count; i++) actual[i].Should().Equal(expected[i], "query {0}", i);
            ties.Should().BeGreaterThan(100, "twins must tie");
        }

        [Fact]
        public void NearestK_LargePrimitivesBesideAnInfiniteOne_AreFoundAtTheirOwnDistance()
        {
            // Arrange: the infinite sphere makes the root box infinite, so only each node's own box tells how large
            // the coordinates below it are; the points are near the origin and next to a planet-sized surface
            var rng = new Random(5);
            int missed = 0, queries = 0;

            // Act
            for (int i = 0; i < 2000; i++)
            {
                double r = 6.4e6 * (1 + rng.NextDouble());
                var prims = new[] { new Sphere4(0, 0, 0, double.PositiveInfinity), new Sphere4(r + rng.NextDouble(), 0, 0, r), new Sphere4(0, -r - rng.NextDouble(), 0, r) };
                var bvh = new FlatSphereBvh { LeafSize = 1 };
                bvh.Build(prims);
                double x = rng.NextDouble() * 1e-3, y = rng.NextDouble() * 1e-3;
                var expected = PrimitiveHarness<Sphere4, SphereOps>.BruteForceNearestK(prims, x, y, 0, 3, double.PositiveInfinity);
                foreach (var (_, limit) in expected.Skip(1))
                {
                    queries++;
                    var actual = PrimitiveHarness<Sphere4, SphereOps>.NearestK(bvh, x, y, 0, 3, limit);
                    if (!actual.SequenceEqual(PrimitiveHarness<Sphere4, SphereOps>.BruteForceNearestK(prims, x, y, 0, 3, limit))) missed++;
                }
            }

            // Assert
            queries.Should().Be(4000);
            missed.Should().Be(0);
        }

        [Fact]
        public void DynamicNearestK_ProxiesThatShareUserData_AreEachReported()
        {
            // Arrange: four proxies at the same distance, two with user data 5 and two with 3
            var tree = new DynamicSphereTree(4);
            foreach (int userData in new[] { 5, 3, 5, 3 }) tree.CreateProxy(new Sphere4(10, 0, 0, 1), userData);
            tree.CreateProxy(new Sphere4(-20, 0, 0, 1), 1);
            var hits = new BvhHit[6];

            // Act
            var two = hits.Take(tree.NearestK(0, 0, 0, hits.AsSpan(0, 2))).Select(h => (h.Index, h.Distance)).ToArray();
            var three = hits.Take(tree.NearestK(0, 0, 0, hits.AsSpan(0, 3))).Select(h => (h.Index, h.Distance)).ToArray();
            var all = hits.Take(tree.NearestK(0, 0, 0, hits)).Select(h => (h.Index, h.Distance)).ToArray();

            // Assert
            two.Should().Equal((3, 9.0), (3, 9.0));
            three.Should().Equal((3, 9.0), (3, 9.0), (5, 9.0));
            all.Should().Equal((3, 9.0), (3, 9.0), (5, 9.0), (5, 9.0), (1, 19.0));
        }

        [Fact]
        public void NearestK_ShortSpanEmptyTreeAndFewPrimitives()
        {
            // Arrange
            var spheres = new[] { new Sphere4(5, 0, 0, 1), new Sphere4(double.NaN, 0, 0, 1), new Sphere4(-3, 0, 0, 1), new Sphere4(0, 0, 0, double.PositiveInfinity) };
            var bvh = new FlatSphereBvh();
            var empty = new FlatSphereBvh();
            var untouched = new BvhHit { Index = 77, Distance = 7.5 };
            var hits = Enumerable.Repeat(untouched, 6).ToArray();

            // Act
            bvh.Build(spheres);
            empty.Build(ReadOnlySpan<Sphere4>.Empty);
            int none = bvh.NearestK(0, 0, 0, Span<BvhHit>.Empty);
            int fromEmpty = empty.NearestK(0, 0, 0, hits);
            int emptyNearest = empty.Nearest(0, 0, 0, 100, out double emptyDistance);
            int count = bvh.NearestK(0, 0, 0, hits);
            int viaStatic = FlatBvh.NearestK(bvh.Nodes, bvh.Primitives, bvh.LeafToInput, 0, 0, 0, hits.AsSpan(4, 1), 3);

            // Assert
            none.Should().Be(0);
            fromEmpty.Should().Be(0);
            emptyNearest.Should().Be(-1);
            emptyDistance.Should().Be(double.PositiveInfinity);
            count.Should().Be(3, "the NaN sphere has no distance");
            hits.Take(3).Select(h => (h.Index, h.Distance)).Should().Equal((3, double.NegativeInfinity), (2, 2.0), (0, 4.0));
            hits[3].Should().Be(untouched, "elements past the count are left alone");
            viaStatic.Should().Be(1);
            hits[4].Index.Should().Be(3);
            hits[5].Should().Be(untouched);
        }
    }
}
