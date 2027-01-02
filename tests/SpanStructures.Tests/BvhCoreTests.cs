using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using SpanStructures;
using FluentAssertions;
using Xunit;

namespace SpanStructures.Tests
{
    public class BvhCoreTests
    {
        [Theory]
        [InlineData(0)]
        [InlineData(1)]
        [InlineData(2)]
        [InlineData(5)]
        [InlineData(37)]
        [InlineData(2000)]
        public void FlatBvh_AllQueries_MatchBruteForce(int n)
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(n, n + 1);
            var queries = BvhTestData.RandomQueries(spheres, 200, 99);
            var bvh = new FlatSphereBvh();

            // Act
            bvh.Build(spheres);
            var actual = BvhTestData.Run(bvh, queries);

            // Assert
            actual.Should().BeEquivalentTo(BvhTestData.BruteForce(spheres, queries), o => o.WithStrictOrdering());
        }

        [Theory]
        [InlineData(1)]
        [InlineData(16)]
        public void FlatBvh_OtherLeafSizes_MatchBruteForce(int leafSize)
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(1000, 12);
            var queries = BvhTestData.RandomQueries(spheres, 200, 13);
            var bvh = new FlatSphereBvh { LeafSize = leafSize };

            // Act
            bvh.Build(spheres);
            var actual = BvhTestData.Run(bvh, queries);

            // Assert
            actual.Should().BeEquivalentTo(BvhTestData.BruteForce(spheres, queries), o => o.WithStrictOrdering());
        }

        [Fact]
        public void FlatBvh_RefitAndRebuildUnderMotion_MatchBruteForce()
        {
            // Arrange
            var spheres = BvhTestData.RandomSpheres(1500, 3);
            var rng = new Random(4);
            var velocity = Enumerable.Range(0, spheres.Length).Select(_ => (rng.NextDouble() - 0.5) * 4e4).ToArray();
            var bvh = new FlatSphereBvh();
            bvh.Build(spheres);
            var checkpoints = new List<(Sphere4[] spheres, TestQuery[] queries, QueryResults actual)>();

            // Act
            for (int tick = 0; tick < 60; tick++)
            {
                for (int i = 0; i < spheres.Length; i++)
                {
                    spheres[i].X += velocity[i];
                    spheres[i].Y -= velocity[i] * 0.5;
                    bvh.Set(i, spheres[i]);
                }
                bvh.RefitOrRebuild();
                if (tick % 20 == 19)
                {
                    var snapshot = (Sphere4[])spheres.Clone();
                    var queries = BvhTestData.RandomQueries(snapshot, 100, tick);
                    checkpoints.Add((snapshot, queries, BvhTestData.Run(bvh, queries)));
                }
            }

            // Assert
            bvh.Rebuilds.Should().BeGreaterThan(1, "coherent motion degrades the refitted tree past the threshold");
            foreach (var (snapshot, queries, actual) in checkpoints)
                actual.Should().BeEquivalentTo(BvhTestData.BruteForce(snapshot, queries), o => o.WithStrictOrdering());
        }

        [Fact]
        public void FlatBvh_Refit_LeafBoxesEqualScalarEncapsulation()
        {
            // Arrange: negative, signed-zero, NaN and infinite radii, and signed-zero and NaN centers
            var spheres = BvhTestData.RandomSpheres(2000, 11);
            for (int i = 0; i < spheres.Length; i += 7) spheres[i].R = -spheres[i].R;
            for (int i = 3; i < spheres.Length; i += 50) spheres[i].R = -0.0;
            for (int i = 5; i < spheres.Length; i += 97) { spheres[i].X = -0.0; spheres[i].R = -0.0; }
            for (int i = 6; i < spheres.Length; i += 97) { spheres[i].Y = 0.0; spheres[i].R = 0.0; }
            spheres[10].R = double.NaN;
            spheres[20].Z = double.NaN;
            spheres[30].R = double.PositiveInfinity;
            spheres[40].R = double.NegativeInfinity;
            var nodes = new FlatBvhNode[FlatBvh.MaxNodes(spheres.Length)];
            var prims = new Sphere4[spheres.Length];
            var count = FlatBvh.Build(spheres, nodes, prims, new int[spheres.Length], new int[spheres.Length], new FlatBvhBuildItem[spheres.Length], leafSize: 2);
            var span = nodes.AsSpan(0, count);

            // Act
            FlatBvh.Refit(span, prims);

            // Assert: whichever path ran, every leaf box has the bits of the scalar loop
            foreach (var node in span.ToArray().Where(n => n.Count > 0))
            {
                var expected = Box3.Empty;
                for (int k = node.Start; k < node.Start + node.Count; k++) expected.Encapsulate(prims[k]);
                Bits(node.Box).Should().Equal(Bits(expected));
            }

            static long[] Bits(Box3 b) => new[] { b.MinX, b.MinY, b.MinZ, b.MaxX, b.MaxY, b.MaxZ }.Select(BitConverter.DoubleToInt64Bits).ToArray();
        }

        [Fact]
        public void FlatBvh_CoincidentInput_FindsEveryPrimitive()
        {
            // Arrange: zero centroid extent on every axis
            var spheres = Enumerable.Repeat(new Sphere4(1, 2, 3, 10), 3000).ToArray();
            var bvh = new FlatSphereBvh();
            var visitor = new CountVisitor();

            // Act
            bvh.Build(spheres);
            bvh.QueryPoint(1, 2, 3, ref visitor);

            // Assert
            visitor.Count.Should().Be(3000);
        }

        [Fact]
        public void FlatBvh_ExponentiallySpacedInput_StaysWithinStackBoundAndCorrect()
        {
            // Arrange: drives SAH towards maximally unbalanced splits
            var spheres = Enumerable.Range(0, 4000).Select(i => new Sphere4(Math.Pow(1.01, i), 0, 0, 0.001)).ToArray();
            var queries = BvhTestData.RandomQueries(spheres, 200, 5, maxR: 100);
            var bvh = new FlatSphereBvh();

            // Act
            bvh.Build(spheres);
            int depth = MaxDepth(bvh.Nodes);
            var actual = BvhTestData.Run(bvh, queries);

            // Assert
            depth.Should().BeLessThan(FlatBvh.StackSize);
            actual.Should().BeEquivalentTo(BvhTestData.BruteForce(spheres, queries), o => o.WithStrictOrdering());
        }

        private static int MaxDepth(ReadOnlySpan<FlatBvhNode> nodes)
        {
            var depth = new int[nodes.Length];
            int max = 0;
            for (int i = 0; i < nodes.Length; i++)
            {
                max = Math.Max(max, depth[i]);
                if (nodes[i].Count == 0) { depth[i + 1] = depth[i] + 1; depth[nodes[i].Start] = depth[i] + 1; }
            }
            return max;
        }

        [Fact]
        public void DynamicTree_RandomCreateMoveDestroy_StaysValidAndMatchesBruteForce()
        {
            // Arrange
            var rng = new Random(11);
            var tree = new DynamicSphereTree(4, marginAbsolute: 5_000);
            var live = new Dictionary<int, (int proxy, Sphere4 sphere)>();
            var checkpoints = new List<(int validLeaves, int liveCount, Sphere4[] spheres, List<int> ids, TestQuery[] queries, QueryResults actual)>();
            int nextId = 0;

            // Act
            for (int step = 0; step < 6000; step++)
            {
                int op = rng.Next(10);
                if (op < 4 || live.Count < 10)
                {
                    var s = BvhTestData.RandomSpheres(1, rng.Next())[0];
                    live[nextId] = (tree.CreateProxy(s, nextId), s);
                    nextId++;
                }
                else if (op < 8)
                {
                    var key = live.Keys.ElementAt(rng.Next(live.Count));
                    var (proxy, s) = live[key];
                    s.X += (rng.NextDouble() - 0.5) * 3e4;
                    s.Z += (rng.NextDouble() - 0.5) * 3e4;
                    tree.MoveProxy(proxy, s);
                    live[key] = (proxy, s);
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
                    var spheres = ids.Select(k => live[k].sphere).ToArray();
                    var queries = BvhTestData.RandomQueries(spheres, 50, step);
                    checkpoints.Add((tree.Validate(), live.Count, spheres, ids, queries, BvhTestData.Run(tree, queries)));
                }
            }
            int height = tree.Height;

            // Assert
            foreach (var c in checkpoints)
            {
                c.validLeaves.Should().Be(c.liveCount);
                var expected = BvhTestData.BruteForce(c.spheres, c.queries, ids: c.ids);
                c.actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            }
            height.Should().BeLessThan(2 * (int)Math.Ceiling(Math.Log(live.Count + 1, 2)) + 2);
        }

        [Fact]
        public void CoreTypes_AreUnmanagedAndCacheLineSized()
        {
            // Arrange: Burst and NativeArray require unmanaged element types
            var types = new Dictionary<string, bool>
            {
                [nameof(Box3)] = RuntimeHelpers.IsReferenceOrContainsReferences<Box3>(),
                [nameof(Sphere4)] = RuntimeHelpers.IsReferenceOrContainsReferences<Sphere4>(),
                [nameof(FlatBvhNode)] = RuntimeHelpers.IsReferenceOrContainsReferences<FlatBvhNode>(),
                [nameof(DynamicTreeNode)] = RuntimeHelpers.IsReferenceOrContainsReferences<DynamicTreeNode>(),
                [nameof(DynamicTreeState)] = RuntimeHelpers.IsReferenceOrContainsReferences<DynamicTreeState>(),
                [nameof(RayQuery)] = RuntimeHelpers.IsReferenceOrContainsReferences<RayQuery>(),
                [nameof(SphereOps)] = RuntimeHelpers.IsReferenceOrContainsReferences<SphereOps>(),
            };

            // Act
            var sizes = (flat: Unsafe.SizeOf<FlatBvhNode>(), dynamic: Unsafe.SizeOf<DynamicTreeNode>(), sphere: Unsafe.SizeOf<Sphere4>());

            // Assert
            types.Where(t => t.Value).Select(t => t.Key).Should().BeEmpty("core types must be unmanaged");
            sizes.Should().Be((64, 64, 32));
        }

        [Fact]
        public void CoreOperations_DoNotAllocate()
        {
            // Arrange
            int n = 5000;
            var s = BvhTestData.RandomSpheres(n, 8);
            var nodes = new FlatBvhNode[FlatBvh.MaxNodes(n)];
            var prims = new Sphere4[n];
            var l2i = new int[n];
            var i2l = new int[n];
            var items = new FlatBvhBuildItem[s.Length];
            var dnodes = new DynamicTreeNode[2 * n + 2];
            var dspheres = new Sphere4[2 * n + 2];
            var state = new DynamicTreeState();
            var proxies = new int[n];
            RunEveryCoreOperation(); // JIT warm-up

            // Act
            long before = GC.GetAllocatedBytesForCurrentThread();
            RunEveryCoreOperation();
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;

            // Assert
            allocated.Should().Be(0);

            void RunEveryCoreOperation()
            {
                int count = FlatBvh.Build(s, nodes, prims, l2i, i2l, items);
                var span = nodes.AsSpan(0, count);
                FlatBvh.Refit(span, prims);
                FlatBvh.Degradation(span);
                var c = new CountVisitor();
                Span<BvhHit> hits = stackalloc BvhHit[8];
                for (int i = 0; i < 100; i++)
                {
                    FlatBvh.QuerySphere(span, prims, l2i, s[i].X, s[i].Y, s[i].Z, 5e4, ref c);
                    FlatBvh.QueryPoint(span, prims, l2i, s[i].X, s[i].Y, s[i].Z, ref c);
                    var volume = new SphereVolume<Sphere4, SphereOps>(s[i].X, s[i].Y, s[i].Z, 5e4);
                    FlatBvh.Query(span, prims, l2i, ref volume, ref c);
                    FlatBvh.RayCastClosest(span, prims, l2i, s[i].X, s[i].Y, s[i].Z, 1, 0, 0, double.PositiveInfinity, out _);
                    FlatBvh.Nearest(span, prims, l2i, s[i].X, s[i].Y, s[i].Z, out _);
                    FlatBvh.Nearest(span, prims, l2i, s[i].X, s[i].Y, s[i].Z, 5e4, out _);
                    FlatBvh.NearestK(span, prims, l2i, s[i].X, s[i].Y, s[i].Z, hits, 5e5);
                }
                FlatBvh.ForEachOverlappingPair(span, prims, l2i, ref c);
                DynamicTree.Initialize(ref state, dnodes, 1000);
                for (int i = 0; i < n; i++) proxies[i] = DynamicTree.CreateProxy(ref state, dnodes, dspheres, s[i], i);
                for (int i = 0; i < n; i++)
                {
                    var moved = s[i];
                    moved.X += 1e5;
                    DynamicTree.MoveProxy(ref state, dnodes, dspheres, proxies[i], moved);
                }
                for (int i = 0; i < 100; i++)
                {
                    DynamicTree.QuerySphere(state, dnodes, dspheres, s[i].X, s[i].Y, s[i].Z, 5e4, ref c);
                    DynamicTree.QueryPoint(state, dnodes, dspheres, s[i].X, s[i].Y, s[i].Z, ref c);
                    var volume = new SphereVolume<Sphere4, SphereOps>(s[i].X, s[i].Y, s[i].Z, 5e4);
                    DynamicTree.Query(state, dnodes, dspheres, ref volume, ref c);
                    DynamicTree.RayCastClosest(state, dnodes, dspheres, s[i].X, s[i].Y, s[i].Z, 0, 1, 0, double.PositiveInfinity, out _);
                    DynamicTree.Nearest(state, dnodes, dspheres, s[i].X, s[i].Y, s[i].Z, out _);
                    DynamicTree.Nearest(state, dnodes, dspheres, s[i].X, s[i].Y, s[i].Z, 5e4, out _);
                    DynamicTree.NearestK(state, dnodes, dspheres, s[i].X, s[i].Y, s[i].Z, hits, 5e5);
                }
                DynamicTree.ForEachOverlappingPair(state, dnodes, dspheres, ref c);
                for (int i = 0; i < n; i++) DynamicTree.DestroyProxy(ref state, dnodes, proxies[i]);
            }
        }
    }
}
