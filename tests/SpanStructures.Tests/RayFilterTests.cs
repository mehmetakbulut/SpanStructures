using System;
using System.Collections.Generic;
using System.Linq;
using FluentAssertions;
using Xunit;

namespace SpanStructures.Tests
{
    /// <summary>RayCastAny and the filtered ray casts of both trees, compared with a loop over every primitive.</summary>
    public class RayFilterTests
    {
        private const int N = 800, QueryCount = 400;

        /// <summary>Accepts a hit only if a third of the indices is excluded and the distance is past a threshold.</summary>
        private struct SkipSome : IRayFilter
        {
            public double MinT;
            public bool Accept(int index, double t) => index % 3 != 0 && t >= MinT;
        }

        /// <summary>Records every hit and rejects it.</summary>
        private struct RecordAll : IRayFilter
        {
            public List<(int, double)> Hits;
            public bool Accept(int index, double t) { Hits.Add((index, t)); return false; }
        }

        private struct CountAccepted : IRayFilter
        {
            public int Calls;
            public bool Accept(int index, double t) { Calls++; return true; }
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void Spheres_MatchBruteForce(int leafSize)
        {
            var s = BvhTestData.RandomSpheres(N, 1);
            s[3].X = double.NaN; s[5].R = -s[5].R; s[8] = s[7]; // invalid, never matching, and a tie
            CompareWithBruteForce<Sphere4, SphereOps>(s, leafSize);
        }

        [Fact]
        public void Aabbs_MatchBruteForce() => CompareWithBruteForce<Aabb, AabbOps>(
            BvhTestData.RandomSpheres(N, 2).Select(s => new Aabb(s.X - s.R, s.Y - s.R, s.Z - s.R, s.X + s.R, s.Y + s.R, s.Z + s.R)).ToArray(), 4);

        [Fact]
        public void Capsules_MatchBruteForce() => CompareWithBruteForce<Capsule, CapsuleOps>(
            BvhTestData.RandomSpheres(N, 3).Select(s => new Capsule(s.X, s.Y, s.Z, s.X + 2 * s.R, s.Y - s.R, s.Z, s.R)).ToArray(), 4);

        [Fact]
        public void Triangles_MatchBruteForce() => CompareWithBruteForce<Triangle, TriangleOps>(
            BvhTestData.RandomSpheres(N, 4, maxR: 60_000).Select(s => new Triangle(s.X, s.Y, s.Z, s.X + 2 * s.R, s.Y, s.Z + s.R, s.X, s.Y + 2 * s.R, s.Z)).ToArray(), 4);

        private static void CompareWithBruteForce<T, TOps>(T[] prims, int leafSize) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            // Arrange
            var ops = new TOps();
            var bvh = new FlatPrimitiveBvh<T, TOps> { LeafSize = leafSize };
            bvh.Build(prims);
            var tree = new DynamicPrimitiveTree<T, TOps>(marginAbsolute: 500);
            for (int i = 0; i < prims.Length; i++) tree.CreateProxy(prims[i], i);
            var queries = BvhTestData.RandomQueries(BvhTestData.RandomSpheres(N, 5), QueryCount, 6);
            int hits = 0, misses = 0, skipped = 0;

            for (int q = 0; q < queries.Length; q++)
            {
                var o = queries[q];
                var ray = new RayQuery(o.X, o.Y, o.Z, o.DX, o.DY, o.DZ);
                double maxT = q % 4 == 0 ? double.PositiveInfinity : 1e5 * (1 + q % 7);
                var filter = new SkipSome { MinT = q % 2 == 0 ? 0 : 5e4 };
                var all = new List<(int Index, double T)>();
                for (int i = 0; i < prims.Length; i++)
                {
                    double t = ops.Ray(prims[i], ray);
                    if (t <= maxT && t < double.PositiveInfinity) all.Add((i, t));
                }
                var accepted = all.Where(h => filter.Accept(h.Index, h.T)).OrderBy(h => h.T).ThenBy(h => h.Index).ToList();
                (int, double) expected = accepted.Count > 0 ? accepted[0] : (-1, maxT);

                // Act
                int flat = bvh.RayCastClosest(ray, maxT, ref filter, out double flatT);
                int dynamic = tree.RayCastClosest(ray, maxT, ref filter, out double dynamicT);
                var flatHits = new RecordAll { Hits = new List<(int, double)>() };
                var dynamicHits = new RecordAll { Hits = new List<(int, double)>() };
                int flatNone = bvh.RayCastClosest(ray, maxT, ref flatHits, out double flatNoneT);
                int dynamicNone = tree.RayCastClosest(ray, maxT, ref dynamicHits, out double dynamicNoneT);
                var flatAnyHits = new RecordAll { Hits = new List<(int, double)>() };
                var dynamicAnyHits = new RecordAll { Hits = new List<(int, double)>() };

                // Assert: the closest accepted hit
                (flat, flatT).Should().Be(expected, "flat query {0}", q);
                (dynamic, dynamicT).Should().Be(expected, "dynamic query {0}", q);

                // Assert: any hit, with and without the filter
                bvh.RayCastAny(ray, maxT).Should().Be(all.Count > 0);
                tree.RayCastAny(ray, maxT).Should().Be(all.Count > 0);
                bvh.RayCastAny(o.X, o.Y, o.Z, o.DX, o.DY, o.DZ, maxT).Should().Be(all.Count > 0);
                tree.RayCastAny(o.X, o.Y, o.Z, o.DX, o.DY, o.DZ, maxT).Should().Be(all.Count > 0);
                bvh.RayCastAny(ray, maxT, ref filter).Should().Be(accepted.Count > 0);
                tree.RayCastAny(ray, maxT, ref filter).Should().Be(accepted.Count > 0);

                // Assert: a filter that rejects everything sees every hit once, and the cast reports a miss
                (flatNone, flatNoneT, dynamicNone, dynamicNoneT).Should().Be((-1, maxT, -1, maxT));
                bvh.RayCastAny(ray, maxT, ref flatAnyHits).Should().BeFalse();
                tree.RayCastAny(ray, maxT, ref dynamicAnyHits).Should().BeFalse();
                foreach (var seen in new[] { flatHits, dynamicHits, flatAnyHits, dynamicAnyHits })
                    seen.Hits.OrderBy(h => h.Item1).Should().Equal(all);

                if (all.Count > 0) hits++; else misses++;
                if (all.Count > 0 && expected.Item1 != all.OrderBy(h => h.T).First().Index) skipped++;
            }
            hits.Should().BeGreaterThan(0);
            misses.Should().BeGreaterThan(0);
            skipped.Should().BeGreaterThan(0, "the filter must change some answers");
        }

        [Theory]
        [InlineData(9.0, true)]
        [InlineData(8.999, false)]
        [InlineData(0.0, false)]
        [InlineData(-1.0, false)]
        [InlineData(double.NaN, false)]
        [InlineData(double.PositiveInfinity, true)]
        public void RayCastAny_IsClosedAtMaxT(double maxT, bool expected)
        {
            // Arrange
            var s = new[] { new Sphere4(10, 0, 0, 1) };
            var bvh = new FlatSphereBvh();
            bvh.Build(s);
            var tree = new DynamicSphereTree();
            tree.CreateProxy(s[0], -1); // RayCastClosest cannot tell this proxy from a miss, RayCastAny can

            // Act and assert
            bvh.RayCastAny(0, 0, 0, 1, 0, 0, maxT).Should().Be(expected);
            tree.RayCastAny(0, 0, 0, 1, 0, 0, maxT).Should().Be(expected);
        }

        [Fact]
        public void EmptyTrees_HitNothingAndNeverAskTheFilter()
        {
            // Arrange
            var ray = new RayQuery(0, 0, 0, 1, 0, 0);
            var filter = new CountAccepted();
            var bvh = new FlatSphereBvh();
            var tree = new DynamicSphereTree();

            // Act and assert
            bvh.RayCastAny(ray, 10).Should().BeFalse();
            tree.RayCastAny(ray, 10).Should().BeFalse();
            bvh.RayCastClosest(ray, 10, ref filter, out double flatT).Should().Be(-1);
            tree.RayCastClosest(ray, 10, ref filter, out double dynamicT).Should().Be(-1);
            (flatT, dynamicT, filter.Calls).Should().Be((10, 10, 0));
        }

        [Fact]
        public void RayCastAny_StopsAtTheFirstAcceptedHit()
        {
            // Arrange
            var s = Enumerable.Range(1, 50).Select(i => new Sphere4(10 * i, 0, 0, 1)).ToArray();
            var bvh = new FlatSphereBvh();
            bvh.Build(s);
            var tree = new DynamicSphereTree();
            for (int i = 0; i < s.Length; i++) tree.CreateProxy(s[i], i);
            var ray = new RayQuery(0, 0, 0, 1, 0, 0);
            var flat = new CountAccepted();
            var dynamic = new CountAccepted();

            // Act
            bool flatHit = bvh.RayCastAny(ray, 1e6, ref flat), dynamicHit = tree.RayCastAny(ray, 1e6, ref dynamic);

            // Assert
            (flatHit, dynamicHit, flat.Calls, dynamic.Calls).Should().Be((true, true, 1, 1));
        }

        [Fact]
        public void SphereStatics_MatchTheOwners()
        {
            // Arrange
            var s = BvhTestData.RandomSpheres(300, 7);
            var bvh = new FlatSphereBvh();
            bvh.Build(s);
            var tree = new DynamicSphereTree();
            for (int i = 0; i < s.Length; i++) tree.CreateProxy(s[i], i);
            var filter = new SkipSome();

            foreach (var q in BvhTestData.RandomQueries(s, 200, 8))
            {
                var ray = new RayQuery(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ);

                // Act and assert
                FlatBvh.RayCastAny(bvh.Nodes, bvh.Primitives, bvh.LeafToInput, q.X, q.Y, q.Z, q.DX, q.DY, q.DZ, 5e5).Should().Be(bvh.RayCastAny(ray, 5e5));
                DynamicTree.RayCastAny(tree.State, tree.Nodes, tree.Primitives, q.X, q.Y, q.Z, q.DX, q.DY, q.DZ, 5e5).Should().Be(tree.RayCastAny(ray, 5e5));
                FlatBvh.RayCastAny(bvh.Nodes, bvh.Primitives, bvh.LeafToInput, ray, 5e5, ref filter).Should().Be(bvh.RayCastAny(ray, 5e5, ref filter));
                DynamicTree.RayCastAny(tree.State, tree.Nodes, tree.Primitives, ray, 5e5, ref filter).Should().Be(tree.RayCastAny(ray, 5e5, ref filter));
                int expected = bvh.RayCastClosest(ray, 5e5, ref filter, out double t);
                FlatBvh.RayCastClosest(bvh.Nodes, bvh.Primitives, bvh.LeafToInput, ray, 5e5, ref filter, out double flatT).Should().Be(expected);
                DynamicTree.RayCastClosest(tree.State, tree.Nodes, tree.Primitives, ray, 5e5, ref filter, out double dynamicT).Should().Be(expected);
                (flatT, dynamicT).Should().Be((t, t));
            }
        }

        [Fact]
        public void DynamicTree_ShortSpans_HitNothing()
        {
            // Arrange
            var tree = new DynamicSphereTree();
            tree.CreateProxy(new Sphere4(10, 0, 0, 1), 0);
            var state = tree.State;
            int shorter = state.Capacity - 1;

            // Act and assert
            DynamicTree.RayCastAny(state, tree.Nodes.Slice(0, shorter), tree.Primitives, 0, 0, 0, 1, 0, 0, 100).Should().BeFalse();
            DynamicTree.RayCastAny(state, tree.Nodes, tree.Primitives.Slice(0, shorter), 0, 0, 0, 1, 0, 0, 100).Should().BeFalse();
        }
    }
}
