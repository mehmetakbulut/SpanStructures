using System;
using System.Collections.Generic;
using SpanStructures;
using NUnit.Framework;
using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;

namespace BurstSmokeTest.Tests
{
    public class FlatBvhJobsTests
    {
        private struct ListVisitor : IHitVisitor
        {
            public List<int> Hits;

            public bool Hit(int index)
            {
                Hits.Add(index);
                return true;
            }
        }

        [Test]
        public void BurstJobs_OnRandomInput_MatchManagedFlatSphereBvh()
        {
            // Arrange
            Assert.That(BurstCompiler.IsEnabled, Is.True, "Enable Jobs > Burst > Enable Compilation");
            const int n = 2000, queryCount = 500;
            var rng = new Random(20261204);
            var input = new Sphere4[n];
            for (int i = 0; i < n; i++)
            {
                input[i] = RandomSphere(rng, 1e5, 10, 5_000);
                if (i % 97 == 0) input[i].R = -input[i].R;      // R <= 0 never matches
                if (i % 101 == 0) input[i].X = double.NaN;       // non-finite input never matches
                if (i % 103 == 0) input[i].R = double.PositiveInfinity;
            }
            var queries = new Sphere4[queryCount];
            for (int q = 0; q < queryCount; q++) queries[q] = RandomSphere(rng, 1e5, 100, 20_000);
            queries[0].R = 0;
            queries[1].Y = double.NaN;

            var managed = new FlatSphereBvh();
            managed.Build(input);

            var nInput = new NativeArray<Sphere4>(input, Allocator.TempJob);
            var nQueries = new NativeArray<Sphere4>(queries, Allocator.TempJob);
            var nodes = new NativeArray<FlatBvhNode>(FlatBvh.MaxNodes(n), Allocator.TempJob);
            var prims = new NativeArray<Sphere4>(n, Allocator.TempJob);
            var leafToInput = new NativeArray<int>(n, Allocator.TempJob);
            var inputToLeaf = new NativeArray<int>(n, Allocator.TempJob);
            var nodeCount = new NativeReference<int>(Allocator.TempJob);
            var buildInBurst = new NativeReference<bool>(Allocator.TempJob);
            var queryInBurst = new NativeReference<bool>(Allocator.TempJob);
            var hits = new NativeList<int>(queryCount * 16, Allocator.TempJob);
            var hitStart = new NativeArray<int>(queryCount + 1, Allocator.TempJob);
            try
            {
                // Act
                var build = new BuildFlatBvhJob
                {
                    Input = nInput, Nodes = nodes, Prims = prims, LeafToInput = leafToInput, InputToLeaf = inputToLeaf,
                    NodeCount = nodeCount, RanInBurst = buildInBurst,
                }.Schedule();
                new QuerySphereJob
                {
                    Nodes = nodes, Prims = prims, LeafToInput = leafToInput, NodeCount = nodeCount, Queries = nQueries,
                    Hits = hits, HitStart = hitStart, RanInBurst = queryInBurst,
                }.Schedule(build).Complete();

                // Assert: both jobs ran as Burst code and built the same tree as the managed owner
                Assert.That(buildInBurst.Value, Is.True, "BuildFlatBvhJob ran as managed code");
                Assert.That(queryInBurst.Value, Is.True, "QuerySphereJob ran as managed code");
                Assert.That(nodeCount.Value, Is.EqualTo(managed.NodeCount));
                for (int i = 0; i < nodeCount.Value; i++)
                {
                    FlatBvhNode a = nodes[i], b = managed.Nodes[i];
                    Assert.That(a.Start == b.Start && a.Count == b.Count && a.BuildArea.Equals(b.BuildArea) && SameBox(a.Box, b.Box), $"node {i} differs");
                }
                for (int i = 0; i < n; i++) Assert.That(leafToInput[i], Is.EqualTo(managed.LeafToInput[i]), $"leafToInput[{i}]");

                // Assert: every query reports the same input indices
                long total = 0;
                for (int q = 0; q < queryCount; q++)
                {
                    var expected = new ListVisitor { Hits = new List<int>() };
                    managed.QuerySphere(queries[q].X, queries[q].Y, queries[q].Z, queries[q].R, ref expected);
                    var actual = new List<int>();
                    for (int k = hitStart[q]; k < hitStart[q + 1]; k++) actual.Add(hits[k]);
                    CollectionAssert.AreEquivalent(expected.Hits, actual, $"query {q}");
                    total += actual.Count;
                }
                Assert.That(total, Is.GreaterThan(0), "the random input produced no hits; the comparison proves nothing");
            }
            finally
            {
                nInput.Dispose(); nQueries.Dispose(); nodes.Dispose(); prims.Dispose(); leafToInput.Dispose(); inputToLeaf.Dispose();
                nodeCount.Dispose(); buildInBurst.Dispose(); queryInBurst.Dispose(); hits.Dispose(); hitStart.Dispose();
            }
        }

        private static Sphere4 RandomSphere(Random rng, double extent, double rMin, double rMax) =>
            new Sphere4((rng.NextDouble() * 2 - 1) * extent, (rng.NextDouble() * 2 - 1) * extent, (rng.NextDouble() * 2 - 1) * extent,
                        rMin + rng.NextDouble() * (rMax - rMin));

        private static bool SameBox(in Box3 a, in Box3 b) =>
            a.MinX.Equals(b.MinX) && a.MinY.Equals(b.MinY) && a.MinZ.Equals(b.MinZ) &&
            a.MaxX.Equals(b.MaxX) && a.MaxY.Equals(b.MaxY) && a.MaxZ.Equals(b.MaxZ);
    }
}
