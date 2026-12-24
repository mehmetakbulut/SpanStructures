using System;
using System.Collections.Generic;
using System.Linq;
using SpanStructures;
using FluentAssertions;
using Xunit;

namespace SpanStructures.Tests
{
    public class BvhEdgeCaseTests
    {
        [Theory]
        [InlineData(double.NaN)]
        [InlineData(double.PositiveInfinity)]
        [InlineData(double.NegativeInfinity)]
        [InlineData(double.MaxValue)]
        public void Bin_NonFiniteOrOutOfRangeCentroid_IsClampedToValidBin(double centroid)
        {
            // Arrange: (int)NaN is int.MinValue on Mono, .NET <= 8 and x64 Burst, so the index must be clamped first
            double scale = FlatBvh.Bins / 1e6 * 0.999999;

            // Act
            int bin = FlatBvh.Bin(centroid, 0, scale);

            // Assert
            bin.Should().BeInRange(0, FlatBvh.Bins - 1);
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        [InlineData(16)]
        public void NonFiniteInputs_BuildAndNeverMatch(int leafSize)
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(500, 7);
            spheres[3] = new Sphere4(double.NaN, 0, 0, 100);
            spheres[10] = new Sphere4(double.PositiveInfinity, 0, 0, 100);
            spheres[20] = new Sphere4(0, double.NegativeInfinity, 0, 100);
            spheres[30] = new Sphere4(1e308, -1e308, 0, 100);
            spheres[40] = new Sphere4(0, 0, 0, double.PositiveInfinity);
            spheres[50] = new Sphere4(0, 0, 0, double.NaN);
            var queries = BvhTestData.RandomQueries(spheres, 200, 1);
            var bvh = new FlatSphereBvh { LeafSize = leafSize };

            // Act
            bvh.Build(spheres);
            var sphereHits = queries.Select(q => BvhTestData.Sphere(bvh, q.X, q.Y, q.Z, q.R)).ToList();
            var originHits = BvhTestData.Sphere(bvh, 0, 0, 0, 1);
            bool rebuiltWithoutChange = bvh.RefitOrRebuild();

            // Assert
            var expected = BvhTestData.BruteForce(spheres, queries, pairs: false, nearest: false).SphereHits;
            sphereHits.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            originHits.Should().Contain(40, "an infinite radius covers everything");
            originHits.Should().NotContain(new[] { 3, 10, 20, 50 }, "non-finite centers and radii never match");
            rebuiltWithoutChange.Should().BeFalse("non-finite boxes must not make the degradation metric NaN");
        }

        [Theory]
        [InlineData(double.NaN, 100)]
        [InlineData(0, double.NaN)]
        [InlineData(0, double.PositiveInfinity)]
        public void DynamicSphereTree_NonFiniteSpheres_MatchBruteForce(double x, double r)
        {
            // Arrange: one kind per case, because an infinite sphere is the closest hit of every ray; relative margin 0, the default
            var spheres = BvhTestData.RandomSpheres(500, 8);
            var poison = new Sphere4(x, 0, 0, r);
            for (int i = 0; i < spheres.Length; i += 50) spheres[i] = poison;
            var moved = (Sphere4[])spheres.Clone();
            for (int i = 0; i < moved.Length; i += 50) moved[i] = new Sphere4(1000 * i, 0, 0, 5_000);
            for (int i = 25; i < moved.Length; i += 50) moved[i] = poison;
            var queries = BvhTestData.RandomQueries(BvhTestData.RandomSpheres(500, 8), 200, 9);
            var tree = new DynamicSphereTree(4, marginAbsolute: 1);
            var proxies = new int[spheres.Length];

            // Act: query after creating the proxies, then after swapping which of them are finite
            for (int i = 0; i < spheres.Length; i++) proxies[i] = tree.CreateProxy(spheres[i], i);
            int createdLeaves = tree.Validate();
            var created = BvhTestData.Run(tree, queries);
            for (int i = 0; i < moved.Length; i++) tree.MoveProxy(proxies[i], moved[i]);
            int movedLeaves = tree.Validate();
            var afterMove = BvhTestData.Run(tree, queries);

            // Assert
            created.Should().BeEquivalentTo(BvhTestData.BruteForce(spheres, queries, pairs: false, nearest: false), o => o.WithStrictOrdering());
            afterMove.Should().BeEquivalentTo(BvhTestData.BruteForce(moved, queries, pairs: false, nearest: false), o => o.WithStrictOrdering());
            createdLeaves.Should().Be(spheres.Length);
            movedLeaves.Should().Be(spheres.Length);
        }

        [Theory]
        [InlineData(double.NaN, 0, 0, 100)]
        [InlineData(0, double.NaN, 0, 100)]
        [InlineData(0, 0, double.NaN, 100)]
        [InlineData(0, 0, 0, double.NaN)]
        [InlineData(double.PositiveInfinity, 0, 0, double.PositiveInfinity)]
        public void SphereOps_Bounds_BoxWithNaN_IsEmpty(double x, double y, double z, double r)
        {
            // Arrange
            var ops = new SphereOps();

            // Act
            var bounds = ops.Bounds(new Sphere4(x, y, z, r));

            // Assert
            bounds.Should().Be(Box3.Empty);
        }

        [Fact]
        public void SphereOps_Bounds_InfiniteRadius_IsUnbounded()
        {
            // Arrange
            var ops = new SphereOps();

            // Act
            var bounds = ops.Bounds(new Sphere4(1, 2, 3, double.PositiveInfinity));

            // Assert
            bounds.Should().Be(new Box3
            {
                MinX = double.NegativeInfinity, MinY = double.NegativeInfinity, MinZ = double.NegativeInfinity,
                MaxX = double.PositiveInfinity, MaxY = double.PositiveInfinity, MaxZ = double.PositiveInfinity,
            });
        }

        [Fact]
        public void DynamicSphereTree_MoveProxyToNaNSphere_ReinsertsOnlyWhenFiniteAgain()
        {
            // Arrange
            var tree = new DynamicSphereTree(4, marginAbsolute: 1);
            var nan = new Sphere4(double.NaN, 0, 0, 100);
            var everything = new[] { new TestQuery(0, 0, 0, 1e6, 0, 0, 0, 1, 0, 0) };
            int finite = tree.CreateProxy(new Sphere4(0, 0, 0, 100), 0);
            int created = tree.CreateProxy(nan, 1);
            tree.CreateProxy(new Sphere4(1000, 0, 0, 100), 2);

            // Act
            bool finiteToNaN = tree.MoveProxy(finite, nan);
            bool nanToNaN = tree.MoveProxy(created, new Sphere4(0, double.NaN, 0, 100));
            int leavesWhileNaN = tree.Validate();
            int[] hitsWhileNaN = BvhTestData.Run(tree, everything).SphereHits[0];
            bool nanToFinite = tree.MoveProxy(created, new Sphere4(5000, 0, 0, 100));
            bool backInsideOldBox = tree.MoveProxy(finite, new Sphere4(0, 0, 0, 100));
            int leavesAfter = tree.Validate();
            int[] hitsAfter = BvhTestData.Run(tree, everything).SphereHits[0];

            // Assert
            finiteToNaN.Should().BeFalse("empty bounds lie inside every box");
            nanToNaN.Should().BeFalse();
            nanToFinite.Should().BeTrue("an empty fat box contains no finite sphere");
            backInsideOldBox.Should().BeFalse("the proxy kept its fat box while it was NaN");
            leavesWhileNaN.Should().Be(3);
            leavesAfter.Should().Be(3);
            hitsWhileNaN.Should().Equal(2);
            hitsAfter.Should().Equal(0, 1, 2);
        }

        [Fact]
        public void NegativeAndZeroRadii_UseSumOfRadiiPredicate()
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(800, 3);
            for (int i = 0; i < spheres.Length; i += 3) spheres[i].R = -spheres[i].R;
            for (int i = 1; i < spheres.Length; i += 7) spheres[i].R = 0;
            var queries = BvhTestData.RandomQueries(spheres, 300, 2, minR: -3e4, maxR: 7e4); // includes negative query ranges
            var bvh = new FlatSphereBvh();

            // Act
            bvh.Build(spheres);
            var actual = queries.Select(q => BvhTestData.Sphere(bvh, q.X, q.Y, q.Z, q.R)).ToList();

            // Assert: the predicate |d| < R + r
            var expected = queries.Select(q => BvhTestData.Sorted(Enumerable.Range(0, spheres.Length).Where(i =>
            {
                double dx = spheres[i].X - q.X, dy = spheres[i].Y - q.Y, dz = spheres[i].Z - q.Z;
                return Math.Sqrt(dx * dx + dy * dy + dz * dz) < spheres[i].R + q.R;
            }))).ToList();
            actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
        }

        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        public void ClosestRayAndNearestTies_ResolveToLowestInputIndex(int farIndex)
        {
            // Arrange: two coincident spheres, plus one far away at the start or the end of the input
            var a = new Sphere4(0, 0, 0, 50);
            var far = new Sphere4(5000, 0, 0, 10);
            var input = farIndex == 0 ? new[] { far, a, a } : new[] { a, a, far };
            int lowestTied = farIndex == 0 ? 1 : 0;
            var bvh = new FlatSphereBvh { LeafSize = 1 };
            bvh.Build(input);

            // Act
            int fromOutside = bvh.RayCastClosest(-1000, 0, 0, 1, 0, 0, double.PositiveInfinity, out var tOutside);
            int fromInside = bvh.RayCastClosest(0, 0, 0, 0, 1, 0, double.PositiveInfinity, out var tInside);
            int nearest = bvh.Nearest(10, 0, 0, out _);

            // Assert
            fromOutside.Should().Be(lowestTied);
            tOutside.Should().Be(950);
            fromInside.Should().Be(lowestTied, "both spheres contain the origin, so both hit at t = 0");
            tInside.Should().Be(0);
            nearest.Should().Be(lowestTied);
        }

        [Fact]
        public void AxisAlignedRay_OriginOnSlabPlane_FindsTangentHit()
        {
            // Arrange: with leaf size 1 the first sphere's own box has its face at y = 10, where the ray starts;
            // dy = dz = 0 makes those inverse direction components infinite
            var spheres = new[] { new Sphere4(0, 0, 0, 10), new Sphere4(500, 500, 500, 1) };
            var bvh = new FlatSphereBvh { LeafSize = 1 };
            bvh.Build(spheres);

            // Act
            int hit = bvh.RayCastClosest(-100, 10, 0, 1, 0, 0, double.PositiveInfinity, out var t);

            // Assert
            spheres[0].Ray(-100, 10, 0, 1, 0, 0).Should().Be(100, "the ray is tangent to the sphere at x = 0");
            hit.Should().Be(0);
            t.Should().Be(100);
        }

        [Theory]
        [InlineData(false)]
        [InlineData(true)]
        public void RefitOrRebuild_DriftingObjects_RebuildsAlsoInsideDistantClusters(bool twoClusters)
        {
            // Arrange
            const int n = 4000;
            var spheres = BvhTestData.RandomSpheres(n, 4, side: 2e6);
            if (twoClusters) for (int i = 0; i < n; i += 2) spheres[i].X += 1.5e11;
            var rng = new Random(5);
            var velocity = Enumerable.Range(0, n * 3).Select(_ => (rng.NextDouble() - 0.5) * 1e4).ToArray();
            var bvh = new FlatSphereBvh();
            bvh.Build(spheres);
            var degradation = new List<double>();

            // Act
            for (int tick = 0; tick < 150; tick++)
            {
                for (int i = 0; i < n; i++)
                {
                    spheres[i].X += velocity[i * 3];
                    spheres[i].Y += velocity[i * 3 + 1];
                    spheres[i].Z += velocity[i * 3 + 2];
                    bvh.Set(i, spheres[i]);
                }
                bvh.RefitOrRebuild();
                degradation.Add(bvh.Degradation);
            }

            // Assert
            degradation.Should().OnlyContain(d => d <= FlatBvh.DefaultRebuildThreshold);
            bvh.Rebuilds.Should().BeGreaterThan(2);
            bvh.Rebuilds.Should().BeLessThan(100, "refits must still be the common case");
        }

        [Theory]
        [InlineData(300)]
        [InlineData(-1)]
        public void FlatSphereBvh_SetOutOfRange_Throws(int index)
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(300, 6);
            var bvh = new FlatSphereBvh();
            bvh.Build(spheres);

            // Act
            Action set = () => bvh.Set(index, spheres[0]);

            // Assert
            set.Should().Throw<ArgumentOutOfRangeException>();
        }

        [Fact]
        public void FlatSphereBvh_BuildFromOwnPrimitives_UsesLeafOrderAsInput()
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(300, 6);
            var bvh = new FlatSphereBvh();
            bvh.Build(spheres);
            var leafOrder = bvh.Primitives.ToArray();

            // Act: the input aliases the tree's own output buffer
            bvh.Build(bvh.Primitives);
            var hits = BvhTestData.Sphere(bvh, 0, 0, 0, 2e5);

            // Assert
            var expected = BvhTestData.Sorted(Enumerable.Range(0, leafOrder.Length).Where(i => leafOrder[i].OverlapsSphere(0, 0, 0, 2e5)));
            hits.Should().Equal(expected);
        }

        [Fact]
        public void DynamicSphereTree_DestroyedProxy_IsRejected()
        {
            // Arrange
            var sphere = new Sphere4(0, 0, 0, 10);
            var tree = new DynamicSphereTree();
            int id = tree.CreateProxy(sphere, 0);
            tree.DestroyProxy(id);

            // Act
            Action destroyAgain = () => tree.DestroyProxy(id);
            Action move = () => tree.MoveProxy(id, sphere);

            // Assert
            destroyAgain.Should().Throw<ArgumentException>();
            move.Should().Throw<ArgumentException>();
        }

        private struct StopAfterFirst : IHitVisitor
        {
            public int Count;
            public bool Hit(int index) { Count++; return false; }
        }

        [Fact]
        public void Visitor_ReturningFalse_StopsTheQuery()
        {
            // Arrange
            var spheres = Enumerable.Repeat(new Sphere4(0, 0, 0, 10), 100).ToArray();
            var bvh = new FlatSphereBvh();
            bvh.Build(spheres);
            var sphereVisitor = new StopAfterFirst();
            var pointVisitor = new StopAfterFirst();

            // Act
            bvh.QuerySphere(0, 0, 0, 1, ref sphereVisitor);
            bvh.QueryPoint(0, 0, 0, ref pointVisitor);

            // Assert
            sphereVisitor.Count.Should().Be(1);
            pointVisitor.Count.Should().Be(1);
        }

        [Fact]
        public void DynamicTree_RelativeMarginUnderMotion_MatchesBruteForce()
        {
            // Arrange
            var rng = new Random(9);
            var spheres = BvhTestData.RandomSpheres(1500, 10);
            var tree = new DynamicSphereTree(4, marginAbsolute: 0, marginRelative: 0.5);
            var ids = new int[spheres.Length];
            for (int i = 0; i < spheres.Length; i++) ids[i] = tree.CreateProxy(spheres[i], i);
            var rounds = new List<(int validLeaves, Sphere4[] spheres, TestQuery[] queries, QueryResults actual)>();

            // Act
            for (int round = 0; round < 3; round++)
            {
                for (int i = 0; i < spheres.Length; i++)
                {
                    spheres[i].X += (rng.NextDouble() - 0.5) * 4e4;
                    spheres[i].R *= 0.8 + rng.NextDouble() * 0.4;
                    tree.MoveProxy(ids[i], spheres[i]);
                }
                var snapshot = (Sphere4[])spheres.Clone();
                var queries = BvhTestData.RandomQueries(snapshot, 100, round);
                rounds.Add((tree.Validate(), snapshot, queries, BvhTestData.Run(tree, queries)));
            }

            // Assert
            foreach (var r in rounds)
            {
                r.validLeaves.Should().Be(spheres.Length);
                var expected = BvhTestData.BruteForce(r.spheres, r.queries, pairs: false, nearest: false);
                r.actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            }
        }

        [Fact]
        public void DynamicTree_CreateProxy_ReturnsNullWhenCapacityIsExhausted()
        {
            // Arrange: proxies need 1 + 2 + 2 nodes, so three fit into five slots and the fourth does not
            var nodes = new DynamicTreeNode[5];
            var spheres = new Sphere4[5];
            var state = new DynamicTreeState();
            DynamicTree.Initialize(ref state, nodes);
            var sphere = new Sphere4(0, 0, 0, 1);

            // Act
            var ids = Enumerable.Range(0, 4).Select(i => DynamicTree.CreateProxy(ref state, nodes, spheres, sphere, i)).ToList();

            // Assert
            ids.Take(3).Should().NotContain(DynamicTree.Null);
            ids[3].Should().Be(DynamicTree.Null);
            DynamicTree.NeedsCapacity(state).Should().BeTrue();
            DynamicTree.Validate(state, nodes).Should().Be(3);
        }
    }
}
