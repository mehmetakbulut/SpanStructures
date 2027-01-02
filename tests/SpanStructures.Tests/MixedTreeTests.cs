using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using FluentAssertions;
using SpanStructures;
using Xunit;
using static SpanStructures.Tests.MixedTestData;

namespace SpanStructures.Tests
{
    /// <summary><see cref="FlatMixedBvh"/> and <see cref="DynamicMixedTree"/> against brute force and the trees of one type.</summary>
    public class MixedTreeTests
    {
        private static QueryResults BruteForce(AnyPrimitive[] scene, TestQuery[] queries, IList<int> ids) =>
            PrimitiveHarness<AnyPrimitive, AnyOps>.BruteForce(scene, queries, ids: ids);

        private static bool SameBytes<T>(ReadOnlySpan<T> a, ReadOnlySpan<T> b) where T : unmanaged =>
            MemoryMarshal.AsBytes(a).SequenceEqual(MemoryMarshal.AsBytes(b));

        [Fact]
        public void PrimitiveId_KeepsTypeAndIndex_AndOrdersByTypeThenIndex()
        {
            // Arrange
            var indices = new[] { 0, 1, 12345, PrimitiveId.MaxCountPerType - 1 };
            var ids = Enum.GetValues<PrimitiveType>().SelectMany(t => indices.Select(i => (t, i, id: new PrimitiveId(t, i)))).ToArray();

            // Act
            var roundTrip = ids.Select(x => (PrimitiveId)x.id.Value).ToArray();

            // Assert
            roundTrip.Select(id => (id.Type, id.Index)).Should().Equal(ids.Select(x => (x.t, x.i)));
            roundTrip.Should().OnlyContain(id => id.IsValid);
            ids.Select(x => x.id.Value).Should().BeInAscendingOrder().And.OnlyHaveUniqueItems();
            new PrimitiveId(PrimitiveType.Sphere, 7).Value.Should().Be(7);
            new PrimitiveId(-1).IsValid.Should().BeFalse();
            (new PrimitiveId(PrimitiveType.Obb, 3).ToString(), new PrimitiveId(-1).ToString()).Should().Be(("Obb 3", "none"));
            (new PrimitiveId(5) == (PrimitiveId)5, new PrimitiveId(5) != (PrimitiveId)5, new PrimitiveId(5).Equals((object)new PrimitiveId(6))).Should().Be((true, false, false));
        }

        // ---- flat tree ----

        [Theory]
        [InlineData(0, 4)]
        [InlineData(1, 1)]
        [InlineData(37, 4)]
        [InlineData(2000, 1)]
        [InlineData(2000, 4)]
        [InlineData(2000, 16)]
        public void Flat_RandomScene_MatchesBruteForce(int n, int leafSize)
        {
            // Arrange
            var scene = RandomPrimitives(n, n + leafSize);
            var split = new MixedScene(scene);
            var queries = Queries(n == 0 ? RandomPrimitives(20, 1) : scene, 200, 7, minR: -2e4);

            // Act
            var bvh = split.Flat(leafSize);
            var actual = Run(bvh, queries);

            // Assert
            actual.Should().BeEquivalentTo(BruteForce(scene, queries, split.Ids), o => o.WithStrictOrdering());
            bvh.Count.Should().Be(n);
            Enum.GetValues<PrimitiveType>().Select(bvh.CountOf).Should().Equal(Enum.GetValues<PrimitiveType>().Select(t => scene.Count(p => p.Type == t)));
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void Flat_WithUnmatchablePrimitives_MatchesBruteForceAndNeverReportsThem(int leafSize)
        {
            // Arrange
            var scene = RandomPrimitives(1000, 5);
            var unmatchable = Unmatchable();
            for (int i = 0; i < scene.Length; i += 20) scene[i] = unmatchable[i / 20 % unmatchable.Length];
            var split = new MixedScene(scene);
            var queries = Queries(RandomPrimitives(1000, 5), 200, 6, minR: -2e4);

            // Act
            var actual = Run(split.Flat(leafSize), queries);
            var reported = actual.SphereHits.Concat(actual.PointHits).SelectMany(h => h)
                .Concat(actual.ClosestRay).Concat(actual.Nearest).Concat(actual.Pairs.SelectMany(p => new[] { p.Item1, p.Item2 })).ToHashSet();

            // Assert
            actual.Should().BeEquivalentTo(BruteForce(scene, queries, split.Ids), o => o.WithStrictOrdering());
            split.Ids.Where((_, i) => i % 20 == 0).Should().NotContain(id => reported.Contains(id));
        }

        [Fact]
        public void Flat_OnlyUnmatchablePrimitives_FindsNothing()
        {
            // Arrange
            var scene = Enumerable.Repeat(Unmatchable(), 5).SelectMany(u => u).ToArray();
            var queries = Queries(RandomPrimitives(50, 1), 20, 2);

            // Act
            var actual = Run(new MixedScene(scene).Flat(), queries);

            // Assert
            actual.SphereHits.Should().OnlyContain(h => h.Length == 0);
            actual.PointHits.Should().OnlyContain(h => h.Length == 0);
            actual.ClosestRay.Should().OnlyContain(i => i == -1);
            actual.Nearest.Should().OnlyContain(i => i == -1);
            actual.Pairs.Should().BeEmpty();
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void Flat_BuildAndRefit_GiveTheNodesOfATreeOverTheWholeScene(int leafSize)
        {
            // Arrange: the same primitives in the same order, with every type and some invalid ones, as one input
            var scene = RandomPrimitives(3000, 8).Concat(Unmatchable()).OrderBy(p => p.Type).ToArray();
            var moved = scene.Select((p, i) => Shift(p, 1e4 * (i % 7))).ToArray();
            var whole = new FlatPrimitiveBvh<AnyPrimitive, AnyOps> { LeafSize = leafSize };
            var split = new MixedScene(scene);

            // Act
            whole.Build(scene);
            var bvh = split.Flat(leafSize);
            bool sameBuild = SameBytes(whole.Nodes, bvh.Nodes) && whole.LeafToInput.ToArray().Select(i => split.Ids[i]).SequenceEqual(bvh.LeafToInput.ToArray());
            for (int i = 0; i < scene.Length; i++) { whole.Set(i, moved[i]); Set(bvh, (PrimitiveId)split.Ids[i], moved[i]); }
            whole.Refit();
            bvh.Refit();

            // Assert
            sameBuild.Should().BeTrue();
            SameBytes(whole.Nodes, bvh.Nodes).Should().BeTrue();
            bvh.Degradation.Should().Be(whole.Degradation).And.BeGreaterThan(1);
            bvh.SahCost.Should().Be(whole.SahCost);
            split.Ids.Select((id, i) => Get(bvh, (PrimitiveId)id).Equals(moved[i])).Should().NotContain(false);
        }

        [Fact]
        public void Flat_Update_RefitsRebuildsOnDegradation_AndRebuildsWhenATypeChangesCount()
        {
            // Arrange
            var scene = RandomPrimitives(1500, 31);
            var nudged = scene.Select(p => Shift(p, 10)).ToArray();
            var shuffled = scene.Select((_, i) => scene[i * 7919 % 1500]).ToArray(); // the same counts, but every primitive moves far
            // as many primitives in all, but one sphere more and one box less
            var recounted = (AnyPrimitive[])scene.Clone();
            recounted[Array.FindIndex(scene, p => p.Type == PrimitiveType.Aabb)] = new Sphere4(1, 2, 3, 4);
            var bvh = new MixedScene(scene).Flat();
            var queries = Queries(scene, 60, 32);
            var steps = new List<(bool rebuilt, int rebuilds, QueryResults actual, QueryResults expected)>();
            void Step(AnyPrimitive[] s)
            {
                var split = new MixedScene(s);
                bool rebuilt = split.Update(bvh, FlatBvh.DefaultRebuildThreshold);
                steps.Add((rebuilt, bvh.Rebuilds, Run(bvh, queries), BruteForce(s, queries, split.Ids)));
            }

            // Act
            Step(nudged);
            Step(shuffled);
            Step(recounted);

            // Assert
            steps.Select(s => (s.rebuilt, s.rebuilds)).Should().Equal((false, 1), (true, 2), (true, 3));
            foreach (var s in steps) s.actual.Should().BeEquivalentTo(s.expected, o => o.WithStrictOrdering());
        }

        [Fact]
        public void Flat_RefitOrRebuild_RebuildsFromTheCurrentPrimitives()
        {
            // Arrange
            var scene = RandomPrimitives(1200, 33);
            var split = new MixedScene(scene);
            var bvh = split.Flat();
            var rng = new Random(35);
            var moved = scene.Select(p => Shift(p, (rng.NextDouble() - 0.5) * 2e6)).ToArray();
            var queries = Queries(moved, 60, 36);

            // Act
            bool first = bvh.RefitOrRebuild();
            for (int i = 0; i < scene.Length; i++) Set(bvh, (PrimitiveId)split.Ids[i], moved[i]);
            bool second = bvh.RefitOrRebuild();
            bool kept = split.Ids.Select((id, i) => Get(bvh, (PrimitiveId)id).Equals(moved[i])).All(same => same);
            var actual = Run(bvh, queries);

            // Assert
            (first, second, kept, bvh.Rebuilds).Should().Be((false, true, true, 2));
            bvh.Degradation.Should().Be(1);
            actual.Should().BeEquivalentTo(BruteForce(moved, queries, split.Ids), o => o.WithStrictOrdering());
        }

        [Fact]
        public void Flat_RebuiltOverOtherScenes_MatchesBruteForce()
        {
            // Arrange: the storage shrinks, grows and loses types
            var bvh = new FlatMixedBvh();
            var results = new List<(QueryResults actual, QueryResults expected)>();

            // Act
            foreach (var (n, types) in new[] { (900, 5), (50, 5), (700, 2), (0, 5), (1500, 3), (300, 1) })
            {
                var scene = RandomPrimitives(n * 5 / types + 20, n + types).Where(p => (int)p.Type < types).Take(n).ToArray();
                var split = new MixedScene(scene);
                var queries = Queries(RandomPrimitives(50, n), 40, n + 1);
                split.Build(bvh);
                results.Add((Run(bvh, queries), BruteForce(scene, queries, split.Ids)));
            }

            // Assert
            foreach (var (actual, expected) in results) actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
        }

        [Fact]
        public void Flat_LeavingOutTypes_BuildsOverTheOthers()
        {
            // Arrange
            var bvh = new FlatMixedBvh();

            // Act
            bvh.Build(capsules: new[] { new Capsule(0, 0, 0, 0, 0, 5, 1) }, obbs: new[] { new Obb(10, 0, 0, 1, 1, 0, -1, 1, 0, 1, 1, 1) });
            var nearCapsule = (PrimitiveId)bvh.Nearest(-3, 0, 0, out double distance);
            var nearObb = (PrimitiveId)bvh.RayCastClosest(20, 0, 0, -1, 0, 0, 100, out double t);

            // Assert
            (nearCapsule.Type, nearCapsule.Index, distance).Should().Be((PrimitiveType.Capsule, 0, 2));
            (nearObb.Type, nearObb.Index).Should().Be((PrimitiveType.Obb, 0));
            t.Should().BeApproximately(10 - Math.Sqrt(2), 1e-9);
            bvh.CountOf(PrimitiveType.Sphere).Should().Be(0);
        }

        [Fact]
        public void Flat_Ties_GoToTheLowestId()
        {
            // Arrange: a sphere, a box and a capsule whose surfaces are all at x = 1, and a second sphere like the first
            var sphere = new Sphere4(2, 0, 0, 1);
            var bvh = new FlatMixedBvh { LeafSize = 1 };

            // Act
            bvh.Build(new[] { new Sphere4(50, 0, 0, 1), sphere, sphere }, new[] { new Aabb(1, -1, -1, 3, 1, 1) }, new[] { new Capsule(2, 0, 0, 2, 0, 3, 1) });
            int ray = bvh.RayCastClosest(0, 0, 0, 1, 0, 0, 100, out double t);
            int nearest = bvh.Nearest(0, 0, 0, out double distance);

            // Assert
            (ray, t, nearest, distance).Should().Be((1, 1, 1, 1));
            NearestK(bvh, 0, 0, 0, 4, 10).Select(h => ((PrimitiveId)h.Item1).ToString()).Should().Equal("Sphere 1", "Sphere 2", "Aabb 0", "Capsule 0");
        }

        [Fact]
        public void Flat_IndexOutOfRangeOfItsType_Throws()
        {
            // Arrange
            var bvh = new FlatMixedBvh();
            bvh.Build(new Sphere4[3], new Aabb[2]);

            // Act
            var calls = new Action[]
            {
                () => bvh.Set(3, default(Sphere4)), () => bvh.Set(-1, default(Sphere4)), () => bvh.Set(2, default(Aabb)), () => bvh.Set(0, default(Obb)),
                () => bvh.GetSphere(3), () => bvh.GetAabb(2), () => bvh.GetCapsule(0), () => bvh.GetTriangle(0), () => bvh.GetObb(-1),
            };

            // Assert
            foreach (var call in calls) call.Should().Throw<ArgumentOutOfRangeException>();
            bvh.Invoking(b => b.Set(2, new Sphere4(1, 1, 1, 1))).Should().NotThrow();
        }

        // ---- dynamic tree ----

        [Fact]
        public void Dynamic_RandomCreateMoveRetypeDestroy_StaysValidAndMatchesBruteForce()
        {
            // Arrange
            var rng = new Random(11);
            var tree = new DynamicMixedTree(4, marginAbsolute: 2_000, marginRelative: 0.25);
            var live = new Dictionary<int, (int proxy, AnyPrimitive primitive)>();
            var checkpoints = new List<(int leaves, int count, int[] perType, bool kept, AnyPrimitive[] scene, List<int> ids, TestQuery[] queries, QueryResults actual)>();
            var unmatchable = Unmatchable();
            int nextId = 0, retyped = 0;

            // Act: moves shift a primitive, replace it by one of another type, or make it unmatchable and later real again
            for (int step = 0; step < 4000; step++)
            {
                int op = rng.Next(10);
                if (op < 4 || live.Count < 10)
                {
                    var p = rng.Next(12) == 0 ? unmatchable[rng.Next(unmatchable.Length)] : RandomPrimitives(1, rng.Next())[0];
                    live[nextId] = (Create(tree, p, nextId), p);
                    nextId++;
                }
                else if (op < 8)
                {
                    var key = live.Keys.ElementAt(rng.Next(live.Count));
                    var (proxy, p) = live[key];
                    var before = p.Type;
                    int kind = rng.Next(10);
                    if (kind < 6) p = Shift(p, (rng.NextDouble() - 0.5) * 3e4);
                    else if (kind < 9) p = RandomPrimitives(1, rng.Next())[0];
                    else p = unmatchable[rng.Next(unmatchable.Length)];
                    if (p.Type != before) retyped++;
                    Move(tree, proxy, p);
                    live[key] = (proxy, p);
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
                    var scene = ids.Select(k => live[k].primitive).ToArray();
                    var queries = Queries(RandomPrimitives(50, step), 50, step);
                    bool kept = live.All(l => Get(tree, l.Value.proxy).Equals(l.Value.primitive) && tree.GetUserData(l.Value.proxy) == l.Key && tree.IsProxy(l.Value.proxy));
                    checkpoints.Add((tree.Validate(), tree.ProxyCount, Enum.GetValues<PrimitiveType>().Select(tree.CountOf).ToArray(), kept, scene, ids, queries, Run(tree, queries)));
                }
            }

            // Assert
            foreach (var c in checkpoints)
            {
                (c.leaves, c.count, c.kept).Should().Be((c.scene.Length, c.scene.Length, true));
                c.perType.Should().Equal(Enum.GetValues<PrimitiveType>().Select(t => c.scene.Count(p => p.Type == t)));
                c.actual.Should().BeEquivalentTo(BruteForce(c.scene, c.queries, c.ids), o => o.WithStrictOrdering());
            }
            retyped.Should().BeGreaterThan(200);
            checkpoints.SelectMany(c => c.actual.PointHits).Should().Contain(h => h.Length > 0);
            checkpoints.SelectMany(c => c.actual.Pairs).Should().NotBeEmpty();
        }

        [Fact]
        public void Dynamic_SameCallsAsATreeOverTheWholeScene_GiveTheSameTree()
        {
            // Arrange
            var scene = RandomPrimitives(900, 41);
            var rng = new Random(42);
            var whole = new DynamicPrimitiveTree<AnyPrimitive, AnyOps>(4, marginAbsolute: 2_000, marginRelative: 0.25);
            var mixed = new DynamicMixedTree(4, marginAbsolute: 2_000, marginRelative: 0.25);
            bool same = true;

            // Act
            var ids = scene.Select((p, i) => (whole: whole.CreateProxy(p, i), mixed: Create(mixed, p, i))).ToArray();
            same &= ids.All(x => x.whole == x.mixed);
            for (int i = 0; i < scene.Length; i += 2)
            {
                var p = i % 3 == 0 ? RandomPrimitives(1, i)[0] : Shift(scene[i], rng.NextDouble() * 1e4);
                same &= whole.MoveProxy(ids[i].whole, p) == Move(mixed, ids[i].mixed, p);
            }
            for (int i = 0; i < scene.Length; i += 5) { whole.DestroyProxy(ids[i].whole); mixed.DestroyProxy(ids[i].mixed); }
            for (int i = 0; i < 100; i++) same &= whole.CreateProxy(scene[i], i) == Create(mixed, scene[i], i);

            // Assert
            same.Should().BeTrue();
            SameBytes(whole.Nodes, mixed.Nodes).Should().BeTrue();
            (mixed.State.Root, mixed.Reinserts, mixed.Height, mixed.Capacity, mixed.NodeCount, mixed.Validate())
                .Should().Be((whole.State.Root, whole.Reinserts, whole.Height, whole.Capacity, whole.NodeCount, whole.Validate()));
            mixed.Reinserts.Should().BeInRange(100, 449);
        }

        [Fact]
        public void Dynamic_DeadProxyOrWrongType_Throws()
        {
            // Arrange
            var tree = new DynamicMixedTree();
            int sphere = tree.CreateProxy(new Sphere4(0, 0, 0, 1), 1);
            int dead = tree.CreateProxy(new Aabb(0, 0, 0, 1, 1, 1), 2);
            tree.DestroyProxy(dead);

            // Act
            var calls = new Action[]
            {
                () => tree.DestroyProxy(dead), () => tree.DestroyProxy(-1), () => tree.MoveProxy(dead, default(Aabb)), () => tree.MoveProxy(999, default(Sphere4)),
                () => tree.GetUserData(dead), () => tree.TypeOf(dead), () => tree.GetAabb(dead), () => tree.GetAabb(sphere), () => tree.GetObb(sphere),
            };

            // Assert
            foreach (var call in calls) call.Should().Throw<ArgumentException>();
            (tree.IsProxy(sphere), tree.IsProxy(dead), tree.ProxyCount, tree.CountOf(PrimitiveType.Aabb)).Should().Be((true, false, 1, 0));
            tree.GetSphere(sphere).Should().Be(new Sphere4(0, 0, 0, 1));
        }

        // ---- both ----

        [Fact]
        public void NearestK_MatchesBruteForceOnBothTrees()
        {
            // Arrange
            var scene = RandomPrimitives(1200, 79, BvhTestData.Side);
            var split = new MixedScene(scene);
            var flat = split.Flat();
            var dynamic = new DynamicMixedTree(marginAbsolute: 500, marginRelative: 0.1);
            var userData = scene.Select((_, i) => 3 * i + 1).ToArray();
            for (int i = 0; i < scene.Length; i++) Create(dynamic, scene[i], userData[i]);
            var actual = new List<(int, double)[]>();
            var expected = new List<(int, double)[]>();

            // Act
            foreach (var q in Queries(scene, 40, 81))
                foreach (double limit in new[] { double.PositiveInfinity, 1e5, 2e4, 0, -50 })
                    foreach (int k in new[] { 1, 5, 33, scene.Length + 3 })
                    {
                        actual.Add(NearestK(flat, q.X, q.Y, q.Z, k, limit));
                        expected.Add(PrimitiveHarness<AnyPrimitive, AnyOps>.BruteForceNearestK(scene, q.X, q.Y, q.Z, k, limit, split.Ids));
                        actual.Add(NearestK(dynamic, q.X, q.Y, q.Z, k, limit));
                        expected.Add(PrimitiveHarness<AnyPrimitive, AnyOps>.BruteForceNearestK(scene, q.X, q.Y, q.Z, k, limit, userData));
                        if (k > 1) continue;
                        int index = flat.Nearest(q.X, q.Y, q.Z, limit, out double distance);
                        actual.Add(index < 0 ? Array.Empty<(int, double)>() : new[] { (index, distance) });
                        expected.Add(expected[^2]);
                        index = dynamic.Nearest(q.X, q.Y, q.Z, limit, out distance);
                        actual.Add(index < 0 ? Array.Empty<(int, double)>() : new[] { (index, distance) });
                        expected.Add(expected[^2]);
                    }

            // Assert
            actual.Should().BeEquivalentTo(expected, o => o.WithStrictOrdering());
            actual.Count(h => h.Length >= 5).Should().BeGreaterThan(100);
        }

        private struct AcceptOdd : IRayFilter
        {
            public bool Accept(int index, double t) => (index & 1) == 1;
        }

        [Fact]
        public void RayCasts_WithLimitAndFilter_MatchBruteForceOnBothTrees()
        {
            // Arrange
            var scene = RandomPrimitives(1500, 91);
            var split = new MixedScene(scene);
            var flat = split.Flat();
            var dynamic = new DynamicMixedTree(marginAbsolute: 500);
            for (int i = 0; i < scene.Length; i++) Create(dynamic, scene[i], split.Ids[i]);
            var ops = new AnyOps();
            var filter = new AcceptOdd();
            int scanned = 0, hits = 0, misses = 0;
            var errors = new List<string>();

            // Act
            foreach (var q in Queries(scene, 300, 92))
            {
                // every other ray points at a primitive 50 km ahead
                ops.Centroid(scene[scanned], out double x, out double y, out double z);
                var ray = scanned++ % 2 == 0 ? new RayQuery(x - 5e4 * q.DX, y - 5e4 * q.DY, z - 5e4 * q.DZ, q.DX, q.DY, q.DZ) : new RayQuery(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ);
                const double MaxT = 2e5;
                var all = scene.Select((p, i) => (t: ops.Ray(p, ray), id: split.Ids[i])).Where(h => h.t <= MaxT).OrderBy(h => h).ToArray();
                var odd = all.Where(h => (h.id & 1) == 1).ToArray();
                int first = all.Length == 0 ? -1 : all[0].id, firstOdd = odd.Length == 0 ? -1 : odd[0].id;
                if (flat.RayCastClosest(ray, MaxT, out _) != first || dynamic.RayCastClosest(ray, MaxT, out _) != first) errors.Add("closest");
                if (flat.RayCastClosest(ray, MaxT, ref filter, out _) != firstOdd || dynamic.RayCastClosest(ray, MaxT, ref filter, out _) != firstOdd) errors.Add("filtered");
                if (flat.RayCastAny(ray, MaxT) != first >= 0 || dynamic.RayCastAny(ray, MaxT) != first >= 0) errors.Add("any");
                if (flat.RayCastAny(ray, MaxT, ref filter) != firstOdd >= 0 || dynamic.RayCastAny(ray, MaxT, ref filter) != firstOdd >= 0) errors.Add("any filtered");
                if (first >= 0) hits++; else misses++;
            }

            // Assert
            errors.Should().BeEmpty();
            hits.Should().BeGreaterThan(50);
            misses.Should().BeGreaterThan(50);
        }

        [Fact]
        public void QueryOverlaps_WithEveryType_MatchesThePairTestOnEveryTree()
        {
            // Arrange
            var scene = RandomPrimitives(1500, 107);
            var volumes = RandomPrimitives(150, 108).Concat(Unmatchable()).ToArray();
            var ops = new AnyOps();

            // Act
            int[] counts = AssertSameOnEveryTree(scene, (volume, item) => ops.Overlaps(volume, item), volumes, QueryOverlaps, QueryOverlaps);

            // Assert
            volumes.Select((v, i) => (v.Type, hit: counts[i] > 0)).Where(x => x.hit).Select(x => x.Type).Distinct().Should().HaveCount(5);
            counts.Sum().Should().BeGreaterThan(400);
            counts.TakeLast(Unmatchable().Length).Should().OnlyContain(c => c == 0);
        }

        /// <summary>
        /// Each volume on flat trees of three leaf sizes and on a dynamic tree with fat boxes, against
        /// <paramref name="overlaps"/> of every item. Returns the number of hits of each volume.
        /// </summary>
        internal static int[] AssertSameOnEveryTree<TV>(AnyPrimitive[] scene, Func<TV, AnyPrimitive, bool> overlaps, TV[] volumes,
                                                        Func<FlatMixedBvh, TV, int[]> flat, Func<DynamicMixedTree, TV, int[]> dynamic)
        {
            var split = new MixedScene(scene);
            var flats = new[] { 1, 4, 16 }.Select(split.Flat).ToArray();
            var tree = new DynamicMixedTree(marginAbsolute: 2000, marginRelative: 0.1);
            for (int i = 0; i < scene.Length; i++) Create(tree, scene[i], split.Ids[i]);
            var counts = new int[volumes.Length];
            for (int q = 0; q < volumes.Length; q++)
            {
                int[] expected = BvhTestData.Sorted(Enumerable.Range(0, scene.Length).Where(i => overlaps(volumes[q], scene[i])).Select(i => split.Ids[i]));
                foreach (var bvh in flats) flat(bvh, volumes[q]).Should().Equal(expected, $"flat tree with leaf size {bvh.LeafSize}, volume {q}");
                dynamic(tree, volumes[q]).Should().Equal(expected, $"dynamic tree, volume {q}");
                counts[q] = expected.Length;
            }
            return counts;
        }

        /// <summary>Reports spheres only, and counts its calls.</summary>
        private struct SpheresOnly : IMixedVolumeQuery
        {
            public int NodeTests, ItemTests;
            public bool MayOverlap(in Box3 nodeBox) { NodeTests++; return true; }
            public bool Overlaps(in Sphere4 item) { ItemTests++; return true; }
            public bool Overlaps(in Aabb item) { ItemTests++; return false; }
            public bool Overlaps(in Capsule item) { ItemTests++; return false; }
            public bool Overlaps(in Triangle item) { ItemTests++; return false; }
            public bool Overlaps(in Obb item) { ItemTests++; return false; }
        }

        [Fact]
        public void Query_KeepsTheStateOfTheVolume()
        {
            // Arrange
            var scene = RandomPrimitives(300, 61);
            var split = new MixedScene(scene);
            var dynamic = new DynamicMixedTree();
            for (int i = 0; i < scene.Length; i++) Create(dynamic, scene[i], i);
            SpheresOnly onFlat = default, onDynamic = default;
            CountVisitor flatHits = default, dynamicHits = default;

            // Act
            split.Flat().Query(ref onFlat, ref flatHits);
            dynamic.Query(ref onDynamic, ref dynamicHits);

            // Assert
            (flatHits.Count, dynamicHits.Count).Should().Be((split.Spheres.Length, split.Spheres.Length));
            (onFlat.ItemTests, onDynamic.ItemTests).Should().Be((300, 300));
            onFlat.NodeTests.Should().BePositive();
            onDynamic.NodeTests.Should().BePositive();
        }

        [Fact]
        public void UpdatesAndQueries_DoNotAllocateOnceTheStorageHasGrown()
        {
            // Arrange
            var scene = new MixedScene(RandomPrimitives(2000, 71));
            var moved = new MixedScene(RandomPrimitives(2000, 71).Select(p => Shift(p, 1e5)).ToArray());
            var flat = new FlatMixedBvh();
            var dynamic = new DynamicMixedTree(marginAbsolute: 1000);
            var ids = new int[scene.Ids.Length];
            var frustum = FrustumVolume.Perspective(0, 0, 0, 1, 0, 0, 0, 0, 1, 1, 1, 10, 1e5);

            // Act
            Pass();
            Pass(); // the scratch memory of RefitOrRebuild grows in the first rebuild
            long before = GC.GetAllocatedBytesForCurrentThread();
            Pass();
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;

            // Assert
            allocated.Should().Be(0);

            void Pass()
            {
                scene.Build(flat);
                moved.Update(flat, 1.5);
                for (int i = 0; i < scene.Spheres.Length; i++) flat.Set(i, scene.Spheres[i]);
                flat.RefitOrRebuild(0);
                int n = 0;
                for (int i = 0; i < scene.Spheres.Length; i++) ids[n++] = dynamic.CreateProxy(scene.Spheres[i], i);
                for (int i = 0; i < scene.Obbs.Length; i++) ids[n++] = dynamic.CreateProxy(scene.Obbs[i], i);
                for (int i = 0; i < scene.Capsules.Length; i++) ids[n++] = dynamic.CreateProxy(scene.Capsules[i], i);
                for (int i = 0; i < scene.Spheres.Length; i++) dynamic.MoveProxy(ids[i], moved.Spheres[i]);
                for (int i = 0; i < 50; i++) dynamic.MoveProxy(ids[i], scene.Boxes[i]);
                var count = new CountVisitor();
                Span<BvhHit> hits = stackalloc BvhHit[8];
                for (int i = 0; i < 50; i++)
                {
                    Sphere4 s = scene.Spheres[i];
                    flat.QuerySphere(s.X, s.Y, s.Z, 5e4, ref count);
                    flat.QueryPoint(s.X, s.Y, s.Z, ref count);
                    flat.Query(ref frustum, ref count);
                    flat.QueryOverlaps(scene.Obbs[i], ref count);
                    flat.RayCastClosest(s.X, s.Y, s.Z, 1, 0, 0, 1e6, out _);
                    flat.NearestK(s.X, s.Y, s.Z, hits);
                    dynamic.QuerySphere(s.X, s.Y, s.Z, 5e4, ref count);
                    dynamic.QueryPoint(s.X, s.Y, s.Z, ref count);
                    dynamic.Query(ref frustum, ref count);
                    dynamic.QueryOverlaps(scene.Capsules[i], ref count);
                    dynamic.RayCastAny(s.X, s.Y, s.Z, 1, 0, 0, 1e6);
                    dynamic.Nearest(s.X, s.Y, s.Z, out _);
                }
                flat.ForEachOverlappingPair(ref count);
                dynamic.ForEachOverlappingPair(ref count);
                while (n > 0) dynamic.DestroyProxy(ids[--n]);
            }
        }
    }
}
