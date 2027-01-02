using System;
using System.Collections.Generic;
using SpanStructures;
using NUnit.Framework;
using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;
using Random = System.Random;

namespace BurstSmokeTest.Tests
{
    /// <summary>
    /// Covers what <see cref="NativeBvhTests"/> and <see cref="NativePrimitiveTests"/> leave out: the native trees' own
    /// methods called from Burst jobs, empty and one-element trees, input that grows, generic jobs that no
    /// RegisterGenericJobType names, a dynamic tree whose ops hold a vertex buffer, custom visitors, caller-defined
    /// volumes, PrimitiveVolume, the ready-made volumes, the job safety checks on the trees and on the ops' containers, argument checks, Dispose(JobHandle) and
    /// Reserve. Trees whose ops are <see cref="ProbedOps{T, TOps}"/> also prove that their jobs ran as Burst code.
    /// </summary>
    public class NativeContainerTests
    {
        private const int Seed = 20261207, QueryCount = 300;
        private const double Extent = 1e5;
        private bool _wasSynchronous;

        [OneTimeSetUp]
        public void CompileBurstSynchronously()
        {
            Assert.That(BurstCompiler.IsEnabled, Is.True, "Enable Jobs > Burst > Enable Compilation");
            _wasSynchronous = BurstCompiler.Options.EnableBurstCompileSynchronously;
            BurstCompiler.Options.EnableBurstCompileSynchronously = true;
        }

        [OneTimeTearDown]
        public void RestoreBurstOptions() => BurstCompiler.Options.EnableBurstCompileSynchronously = _wasSynchronous;

        [SetUp]
        public void ResetProbe() => ManagedCallCounter.Reset();

        [Test]
        public void NativeFlatPrimitiveBvhMethods_CalledFromBurstJob_MatchFlatPrimitiveBvh()
        {
            // Arrange
            const int n = 1000, frames = 32, movedPerFrame = 300;
            const double threshold = 1.2;
            var rng = new Random(Seed);
            Aabb[] input = RandomAabbs(rng, n);
            var managed = new FlatPrimitiveBvh<Aabb, AabbOps> { LeafSize = 3 };
            managed.Build(input);
            var tree = new NativeFlatPrimitiveBvh<Aabb, ProbedOps<Aabb, AabbOps>>(n, Allocator.TempJob, leafSize: 3);
            var nInput = new NativeArray<Aabb>(input, Allocator.TempJob);
            var indices = new NativeArray<int>(movedPerFrame, Allocator.TempJob);
            var values = new NativeArray<Aabb>(movedPerFrame, Allocator.TempJob);
            var got = new NativeArray<Aabb>(movedPerFrame, Allocator.TempJob);
            var stats = new NativeArray<double>(3, Allocator.TempJob);
            int refitOnly = 0, rebuilt = 0;
            try
            {
                new FlatBvhBuildJob<Aabb, ProbedOps<Aabb, AabbOps>> { Tree = tree, Input = nInput }.Schedule().Complete();

                for (int frame = 0; frame < frames; frame++)
                {
                    // Act: replace some boxes, by far every fourth frame; even frames refit, odd frames refit or rebuild
                    double step = frame % 4 == 3 ? 30_000 : 300;
                    for (int k = 0; k < movedPerFrame; k++)
                    {
                        int i = rng.Next(n);
                        input[i] = Moved(input[i], RandomPoint(rng, step));
                        indices[k] = i;
                        values[k] = input[i];
                        managed.Set(i, input[i]);
                    }
                    bool mayRebuild = frame % 2 == 1;
                    new FlatEditJob { Tree = tree, Indices = indices, Values = values, Got = got, Stats = stats, MayRebuild = mayRebuild, Threshold = threshold }
                        .Schedule().Complete();
                    bool managedRebuilt = false;
                    if (mayRebuild) managedRebuilt = managed.RefitOrRebuild(threshold);
                    else managed.Refit();

                    // Assert
                    for (int k = 0; k < movedPerFrame; k++) Assert.That(got[k].Equals(values[k]), $"Get after Set, frame {frame}, element {k}");
                    Assert.That(stats[2] == 1, Is.EqualTo(managedRebuilt), $"RefitOrRebuild result after frame {frame}");
                    Assert.That(tree.Rebuilds, Is.EqualTo(managed.Rebuilds), $"rebuilds after frame {frame}");
                    AssertSameTree(tree, managed);
                    Assert.That(stats[0].Equals(managed.Degradation), $"degradation after frame {frame}");
                    Assert.That(stats[1].Equals(FlatBvh.SahCost(managed.Nodes)), $"SAH cost after frame {frame}");
                    if (mayRebuild)
                    {
                        if (managedRebuilt) rebuilt++;
                        else refitOnly++;
                    }
                }
                AssertNoManagedCalls();
                for (int i = 0; i < n; i++) Assert.That(tree.Get(i).Equals(input[i]), $"Get({i}) at the end");
                Assert.That(rebuilt, Is.GreaterThan(0), "RefitOrRebuild never rebuilt; the rebuild path was never compared");
                Assert.That(refitOnly, Is.GreaterThan(0), "RefitOrRebuild always rebuilt; its refit path was never compared");
            }
            finally
            {
                tree.Dispose(); nInput.Dispose(); indices.Dispose(); values.Dispose(); got.Dispose(); stats.Dispose();
            }
        }

        [Test]
        public void NativeFlatPrimitiveBvh_EmptyAndOneElement_MatchFlatPrimitiveBvh()
        {
            // Arrange: two crossing capsules around the origin
            var one = new[] { new Capsule(-100, 0, 0, 100, 0, 0, 50) };
            var two = new[] { one[0], new Capsule(0, -100, 0, 0, 100, 0, 50) };
            var tree = new NativeFlatPrimitiveBvh<Capsule, ProbedOps<Capsule, CapsuleOps>>(1, Allocator.TempJob);
            var nOne = new NativeArray<Capsule>(one, Allocator.TempJob);
            var nTwo = new NativeArray<Capsule>(two, Allocator.TempJob);
            var output = new NativeArray<double>(SmallTreeJob.OutputLength, Allocator.TempJob);
            try
            {
                // Act: the script of SmallTreeJob in Burst, and the same steps on a managed tree
                new SmallTreeJob { Tree = tree, One = nOne, Two = nTwo, Out = output }.Schedule().Complete();
                AssertNoManagedCalls();
                var managed = new FlatPrimitiveBvh<Capsule, CapsuleOps>();
                var expected = new List<double>();
                managed.Build(ReadOnlySpan<Capsule>.Empty);
                SmallTreeJob.Probe(managed, expected);
                expected.Add(managed.RefitOrRebuild() ? 1 : 0); // Update with empty input refits
                expected.Add(managed.RefitOrRebuild() ? 1 : 0);
                managed.Build(one);
                SmallTreeJob.Probe(managed, expected);
                managed.Build(two);                             // Update with another length rebuilds
                expected.Add(1);
                SmallTreeJob.Probe(managed, expected);
                for (int i = 0; i < two.Length; i++) managed.Set(i, two[i]);
                expected.Add(managed.RefitOrRebuild() ? 1 : 0);
                managed.Build(one);
                expected.Add(1);
                SmallTreeJob.Probe(managed, expected);

                // Assert
                Assert.That(expected.Count, Is.EqualTo(SmallTreeJob.OutputLength));
                for (int i = 0; i < expected.Count; i++)
                    Assert.That(output[i].Equals(expected[i]), $"output {i} ({SmallTreeJob.Label(i)}): {output[i]} != {expected[i]}");
                int pairs = 0;
                while (pairs < expected.Count && SmallTreeJob.Label(pairs) != "pairs after Update(two)") pairs++;
                Assert.That(expected[pairs], Is.EqualTo(1), "the pair of crossing capsules was not found; the comparison proves little");
            }
            finally
            {
                tree.Dispose(); nOne.Dispose(); nTwo.Dispose(); output.Dispose();
            }
        }

        [Test]
        public void FlatBvhUpdateJob_OverAabbs_GrowingInput_RunsInBurstWithoutRegistration()
        {
            // Arrange: no RegisterGenericJobType names FlatBvhUpdateJob<Aabb, ...>; creating it here, in a non-generic
            // method, must be enough for Burst to compile it
            const int frames = 30, growAt = 15, growBy = 200;
            var rng = new Random(Seed + 1);
            Aabb[] input = RandomAabbs(rng, 800 + growBy);
            var velocity = new double3[input.Length];
            for (int i = 0; i < velocity.Length; i++) velocity[i] = RandomPoint(rng, 3_000);
            Aabb[] current = input.AsSpan(0, 800).ToArray();
            var managed = new FlatPrimitiveBvh<Aabb, AabbOps>();
            managed.Build(current);
            var tree = new NativeFlatPrimitiveBvh<Aabb, ProbedOps<Aabb, AabbOps>>(16, Allocator.TempJob);
            var nInput = new NativeArray<Aabb>(current, Allocator.TempJob);
            int thresholdRebuilds = 0;
            try
            {
                // Act: the first update of the empty tree builds it
                new FlatBvhUpdateJob<Aabb, ProbedOps<Aabb, AabbOps>> { Tree = tree, Input = nInput }.Schedule().Complete();
                Assert.That(tree.Rebuilds, Is.EqualTo(1));
                AssertSameTree(tree, managed);

                for (int frame = 0; frame < frames; frame++)
                {
                    if (frame == growAt)
                    {
                        current = input;
                        nInput.Dispose();
                        nInput = new NativeArray<Aabb>(current, Allocator.TempJob);
                        managed.Build(current);
                    }
                    else
                    {
                        for (int i = 0; i < current.Length; i++)
                        {
                            current[i] = Moved(current[i], velocity[i]);
                            managed.Set(i, current[i]);
                        }
                        nInput.CopyFrom(current);
                        if (managed.RefitOrRebuild()) thresholdRebuilds++;
                    }
                    new FlatBvhUpdateJob<Aabb, ProbedOps<Aabb, AabbOps>> { Tree = tree, Input = nInput }.Schedule().Complete();

                    // Assert
                    Assert.That(tree.Rebuilds, Is.EqualTo(managed.Rebuilds), $"rebuilds after frame {frame}");
                    AssertSameTree(tree, managed);
                }
                AssertNoManagedCalls();
                Assert.That(thresholdRebuilds, Is.GreaterThan(0), "the default threshold never rebuilt");
                Assert.That(thresholdRebuilds, Is.LessThan(frames - 1), "every frame rebuilt; refits were never compared");
            }
            finally
            {
                tree.Dispose(); nInput.Dispose();
            }
        }

        [Test]
        public void DynamicTreeJobs_WithVertexBufferOps_MatchDynamicPrimitiveTreeOverExpandedTriangles()
        {
            // Arrange: a height field as a vertex buffer. A far move points a proxy at another triangle of the grid; a
            // near one rotates the indices of its own triangle, which keeps it inside its fat box. No
            // RegisterGenericJobType names the dynamic jobs over int3, so this also shows they need none here.
            const int side = 24;
            var rng = new Random(Seed + 2);
            var vertices = new NativeArray<double3>(side * side, Allocator.TempJob);
            for (int j = 0; j < side; j++)
                for (int i = 0; i < side; i++)
                    vertices[j * side + i] = new double3((i * 2.0 / (side - 1) - 1) * Extent, (rng.NextDouble() * 2 - 1) * 2e4, (j * 2.0 / (side - 1) - 1) * Extent);
            var tris = new List<int3>();
            for (int j = 0; j < side - 1; j++)
                for (int i = 0; i < side - 1; i++)
                {
                    int a = j * side + i;
                    tris.Add(new int3(a, a + 1, a + side));
                    tris.Add(new int3(a + 1, a + side + 1, a + side));
                }
            tris.Add(new int3(0, 0, 1)); // degenerate: matches nothing
            int3[] prims = tris.ToArray();
            int total = prims.Length, first = total * 3 / 4, extra = total - first;
            var moves = new int3[first];
            for (int i = 0; i < first; i++)
                moves[i] = i % 2 == 0 ? prims[i] : i % 3 == 0 ? prims[(i * 7 + 13) % total] : new int3(prims[i].y, prims[i].z, prims[i].x);
            var ops = new IndexedTriangleOps { Vertices = vertices };
            Triangle Expand(int3 t) => ops.Get(t);

            const double marginAbsolute = 10, marginRelative = 0.25;
            var managed = new DynamicPrimitiveTree<Triangle, TriangleOps>(4, marginAbsolute, marginRelative);
            var managedIds = new int[total];
            for (int i = 0; i < first; i++) managedIds[i] = managed.CreateProxy(Expand(prims[i]), i);
            for (int i = 0; i < first; i++) managed.MoveProxy(managedIds[i], Expand(moves[i]));
            for (int i = 0; i < first / 5; i++) managed.DestroyProxy(managedIds[i]);
            for (int i = first; i < total; i++) managedIds[i] = managed.CreateProxy(Expand(prims[i]), i);

            var querySpheres = new Sphere4[QueryCount];
            var rays = new BvhRay[QueryCount];
            for (int q = 0; q < QueryCount; q++)
            {
                double3 c = RandomPoint(rng, Extent);
                querySpheres[q] = new Sphere4(c.x, c.y * 0.2, c.z, 100 + rng.NextDouble() * 20_000);
                double3 o = RandomPoint(rng, Extent);
                double3 d = q % 2 == 0 ? math.normalize(new double3(rng.NextDouble() - 0.5, -1, rng.NextDouble() - 0.5)) : math.normalize(RandomPoint(rng, 1));
                rays[q] = new BvhRay(new double3(o.x, 6e4, o.z), d, 1e6);
            }

            var tree = new NativeDynamicPrimitiveTree<int3, ProbedOps<int3, IndexedTriangleOps>>(4, Allocator.TempJob, marginAbsolute, marginRelative,
                                                                                      new ProbedOps<int3, IndexedTriangleOps> { Inner = ops });
            var nFirst = new NativeArray<int3>(prims.AsSpan(0, first).ToArray(), Allocator.TempJob);
            var nSecond = new NativeArray<int3>(prims.AsSpan(first).ToArray(), Allocator.TempJob);
            var nMoves = new NativeArray<int3>(moves, Allocator.TempJob);
            var userData = new NativeArray<int>(total, Allocator.TempJob);
            for (int i = 0; i < total; i++) userData[i] = i;
            var ids = new NativeArray<int>(total, Allocator.TempJob);
            var nQueries = new NativeArray<Sphere4>(querySpheres, Allocator.TempJob);
            var nRays = new NativeArray<BvhRay>(rays, Allocator.TempJob);
            var sphereHits = new NativeStream(QueryCount, Allocator.TempJob);
            var rayHits = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
            try
            {
                // Act
                JobHandle h = new DynamicTreeCreateJob<int3, ProbedOps<int3, IndexedTriangleOps>> { Tree = tree, Primitives = nFirst, UserData = userData.GetSubArray(0, first), Ids = ids.GetSubArray(0, first) }.Schedule();
                h = new DynamicTreeMoveJob<int3, ProbedOps<int3, IndexedTriangleOps>> { Tree = tree, Ids = ids.GetSubArray(0, first), Primitives = nMoves }.Schedule(h);
                h = new DynamicTreeDestroyJob<int3, ProbedOps<int3, IndexedTriangleOps>> { Tree = tree, Ids = ids.GetSubArray(0, first / 5) }.Schedule(h);
                h = new DynamicTreeCreateJob<int3, ProbedOps<int3, IndexedTriangleOps>> { Tree = tree, Primitives = nSecond, UserData = userData.GetSubArray(first, extra), Ids = ids.GetSubArray(first, extra) }.Schedule(h);
                JobHandle.CombineDependencies(
                    new DynamicTreeQuerySpheresJob<int3, ProbedOps<int3, IndexedTriangleOps>> { Tree = tree, Queries = nQueries, Hits = sphereHits.AsWriter() }.Schedule(QueryCount, 16, h),
                    new DynamicTreeRayCastJob<int3, ProbedOps<int3, IndexedTriangleOps>> { Tree = tree, Rays = nRays, Results = rayHits }.Schedule(QueryCount, 16, h)).Complete();
                AssertNoManagedCalls();

                // Assert: the same ids, moves and structure
                for (int i = 0; i < total; i++) Assert.That(ids[i], Is.EqualTo(managedIds[i]), $"id of proxy {i}");
                Assert.That(tree.Reinserts, Is.EqualTo(managed.Reinserts));
                Assert.That(managed.Reinserts, Is.GreaterThan(0), "no move reinserted; the comparison proves nothing");
                Assert.That(managed.Reinserts, Is.LessThan(first / 2), "every move reinserted; moves inside the fat box were never compared");
                Assert.That(tree.Validate(), Is.EqualTo(managed.Validate()));
                Assert.That(tree.Validate(), Is.EqualTo(total - first / 5));
                Assert.That(tree.NodeCount, Is.EqualTo(managed.NodeCount));
                Assert.That(tree.Height, Is.EqualTo(managed.Height));
                for (int i = first / 5; i < total; i++)
                    Assert.That(tree.Primitives[ids[i]].Equals(i < first ? moves[i] : prims[i]), $"stored primitive of proxy {i}");

                // Assert: the same query results
                long sphereTotal = 0, rayTotal = 0;
                NativeStream.Reader reader = sphereHits.AsReader();
                for (int q = 0; q < QueryCount; q++)
                {
                    Sphere4 s = querySpheres[q];
                    var expected = new ListVisitor { Hits = new List<int>() };
                    managed.QuerySphere(s.X, s.Y, s.Z, s.R, ref expected);
                    List<int> actual = ReadInts(ref reader, q);
                    CollectionAssert.AreEquivalent(expected.Hits, actual, $"sphere query {q}");
                    sphereTotal += actual.Count;

                    BvhRay r = rays[q];
                    int hit = managed.RayCastClosest(r.ToRayQuery(), r.MaxDistance, out double t);
                    Assert.That(rayHits[q].Index, Is.EqualTo(hit), $"ray {q}");
                    Assert.That(rayHits[q].Distance.Equals(t), $"ray {q} distance {rayHits[q].Distance} != {t}");
                    if (hit >= 0) rayTotal++;
                }
                Assert.That(sphereTotal, Is.GreaterThan(0), "no sphere query hit; the comparison proves nothing");
                Assert.That(rayTotal, Is.GreaterThan(QueryCount / 4), "few rays hit the height field; the comparison proves little");
            }
            finally
            {
                tree.Dispose(); vertices.Dispose(); nFirst.Dispose(); nSecond.Dispose(); nMoves.Dispose(); userData.Dispose(); ids.Dispose();
                nQueries.Dispose(); nRays.Dispose(); sphereHits.Dispose(); rayHits.Dispose();
            }
        }

        [Test]
        public void CustomVisitorJobs_OverGenericTrees_MatchManagedQueries()
        {
            // Arrange
            var rng = new Random(Seed + 3);
            Aabb[] boxes = RandomAabbs(rng, 1000);
            Capsule[] capsules = RandomCapsules(rng, 1000);
            var querySpheres = new Sphere4[QueryCount];
            var points = new double3[QueryCount];
            for (int q = 0; q < QueryCount; q++)
            {
                double3 c = RandomPoint(rng, Extent);
                querySpheres[q] = new Sphere4(c.x, c.y, c.z, 100 + rng.NextDouble() * 20_000);
                Capsule near = capsules[rng.Next(capsules.Length)];
                points[q] = q % 2 == 0 ? new double3(near.AX, near.AY, near.AZ) + RandomPoint(rng, 10) : RandomPoint(rng, Extent);
            }
            var flatManaged = new FlatPrimitiveBvh<Aabb, AabbOps>();
            flatManaged.Build(boxes);
            var dynamicManaged = new DynamicPrimitiveTree<Capsule, CapsuleOps>(4);
            for (int i = 0; i < capsules.Length; i++) dynamicManaged.CreateProxy(capsules[i], i);

            var flat = new NativeFlatPrimitiveBvh<Aabb, ProbedOps<Aabb, AabbOps>>(boxes.Length, Allocator.TempJob);
            var dynamic = new NativeDynamicPrimitiveTree<Capsule, ProbedOps<Capsule, CapsuleOps>>(4, Allocator.TempJob);
            var nBoxes = new NativeArray<Aabb>(boxes, Allocator.TempJob);
            var nCapsules = new NativeArray<Capsule>(capsules, Allocator.TempJob);
            var userData = new NativeArray<int>(capsules.Length, Allocator.TempJob);
            for (int i = 0; i < capsules.Length; i++) userData[i] = i;
            var ids = new NativeArray<int>(capsules.Length, Allocator.TempJob);
            var nQueries = new NativeArray<Sphere4>(querySpheres, Allocator.TempJob);
            var nPoints = new NativeArray<double3>(points, Allocator.TempJob);
            var counts = new NativeArray<int>(QueryCount, Allocator.TempJob);
            var firstHits = new NativeArray<int2>(QueryCount, Allocator.TempJob);
            var pointHits = new NativeList<int>(1024, Allocator.TempJob);
            try
            {
                // Act: a parallel job with CountVisitor and an early-stopping visitor, and a job with NativeListHitVisitor
                JobHandle built = new FlatBvhBuildJob<Aabb, ProbedOps<Aabb, AabbOps>> { Tree = flat, Input = nBoxes }.Schedule();
                JobHandle created = new DynamicTreeCreateJob<Capsule, ProbedOps<Capsule, CapsuleOps>> { Tree = dynamic, Primitives = nCapsules, UserData = userData, Ids = ids }.Schedule();
                JobHandle.CombineDependencies(
                    new CountOverlapsJob { Tree = flat, Queries = nQueries, Counts = counts, FirstHits = firstHits }.Schedule(QueryCount, 16, built),
                    new CollectPointHitsJob { Tree = dynamic, Points = nPoints, Hits = pointHits }.Schedule(created)).Complete();
                AssertNoManagedCalls();

                // Assert
                long sphereTotal = 0, pointTotal = 0;
                for (int q = 0; q < QueryCount; q++)
                {
                    Sphere4 s = querySpheres[q];
                    var expected = new ListVisitor { Hits = new List<int>() };
                    flatManaged.QuerySphere(s.X, s.Y, s.Z, s.R, ref expected);
                    Assert.That(counts[q], Is.EqualTo(expected.Hits.Count), $"count of sphere query {q}");
                    if (expected.Hits.Count == 0) Assert.That(firstHits[q].y, Is.Zero, $"stopping visitor of query {q} was called");
                    else
                    {
                        Assert.That(firstHits[q].y, Is.EqualTo(1), $"traversal of query {q} went on after the visitor stopped it");
                        Assert.That(expected.Hits, Does.Contain(firstHits[q].x), $"first hit of query {q}");
                    }
                    sphereTotal += counts[q];
                }
                int k = 0;
                for (int q = 0; q < QueryCount; q++)
                {
                    var actual = new List<int>();
                    for (; pointHits[k] != -1; k++) actual.Add(pointHits[k]);
                    k++;
                    double3 p = points[q];
                    var expected = new ListVisitor { Hits = new List<int>() };
                    dynamicManaged.QueryPoint(p.x, p.y, p.z, ref expected);
                    CollectionAssert.AreEquivalent(expected.Hits, actual, $"point query {q}");
                    pointTotal += actual.Count;
                }
                Assert.That(k, Is.EqualTo(pointHits.Length), "point hits after the last query");
                Assert.That(sphereTotal, Is.GreaterThan(0), "no sphere query hit; the comparison proves nothing");
                Assert.That(pointTotal, Is.GreaterThan(QueryCount / 4), "few point queries hit; the comparison proves little");
            }
            finally
            {
                flat.Dispose(); dynamic.Dispose(); nBoxes.Dispose(); nCapsules.Dispose(); userData.Dispose(); ids.Dispose();
                nQueries.Dispose(); nPoints.Dispose(); counts.Dispose(); firstHits.Dispose(); pointHits.Dispose();
            }
        }

        [Test]
        public void VolumeQueryJob_WithBoxAndFrustumVolumes_MatchesManagedQueries()
        {
            // Arrange
            var rng = new Random(Seed + 6);
            Aabb[] boxes = RandomAabbs(rng, 1000);
            var spheres = new Sphere4[1000];
            for (int i = 0; i < spheres.Length; i++)
            {
                double3 c = RandomPoint(rng, Extent);
                spheres[i] = new Sphere4(c.x, c.y, c.z, 100 + rng.NextDouble() * 6_000);
            }
            spheres[7].X = double.NaN;
            var boxVolumes = new BoxVolume[QueryCount];
            var frusta = new PlaneCullingVolume[QueryCount];
            for (int q = 0; q < QueryCount; q++)
            {
                double3 c = RandomPoint(rng, Extent);
                double3 h = 5_000.0 + (RandomPoint(rng, 1) + 1.0) * 25_000.0;
                boxVolumes[q] = new BoxVolume { Box = new Aabb(c.x - h.x, c.y - h.y, c.z - h.z, c.x + h.x, c.y + h.y, c.z + h.z) };
                frusta[q] = RandomFrustum(rng);
            }
            var flatSpheresManaged = new FlatSphereBvh();
            flatSpheresManaged.Build(spheres);
            var dynamicSpheresManaged = new DynamicSphereTree(4, marginAbsolute: 50);
            var flatBoxesManaged = new FlatPrimitiveBvh<Aabb, AabbOps>();
            flatBoxesManaged.Build(boxes);
            var dynamicBoxesManaged = new DynamicPrimitiveTree<Aabb, AabbOps>(4, marginAbsolute: 50);

            var flatSpheres = new NativeFlatSphereBvh(spheres.Length, Allocator.TempJob);
            var dynamicSpheres = new NativeDynamicSphereTree(4, Allocator.TempJob, marginAbsolute: 50);
            var flatBoxes = new NativeFlatPrimitiveBvh<Aabb, AabbOps>(boxes.Length, Allocator.TempJob);
            var dynamicBoxes = new NativeDynamicPrimitiveTree<Aabb, AabbOps>(4, Allocator.TempJob, marginAbsolute: 50);
            var nBoxVolumes = new NativeArray<BoxVolume>(boxVolumes, Allocator.TempJob);
            var nFrusta = new NativeArray<PlaneCullingVolume>(frusta, Allocator.TempJob);
            var results = new NativeArray<HitSum>(8 * QueryCount, Allocator.TempJob);
            var firstHitCalls = new NativeArray<int>(QueryCount, Allocator.TempJob);
            try
            {
                flatSpheres.Build(spheres);
                flatBoxes.Build(boxes);
                for (int i = 0; i < spheres.Length; i++)
                {
                    dynamicSpheresManaged.CreateProxy(spheres[i], i);
                    dynamicSpheres.CreateProxy(spheres[i], i);
                }
                for (int i = 0; i < boxes.Length; i++)
                {
                    dynamicBoxesManaged.CreateProxy(boxes[i], i);
                    dynamicBoxes.CreateProxy(boxes[i], i);
                }

                // Act: every tree type, queried with both volumes inside one Burst job
                new VolumeQueryJob
                {
                    FlatSpheres = flatSpheres, DynamicSpheres = dynamicSpheres, FlatBoxes = flatBoxes, DynamicBoxes = dynamicBoxes,
                    Boxes = nBoxVolumes, Frusta = nFrusta, Results = results, FirstHitCalls = firstHitCalls,
                }.Schedule().Complete();
                AssertNoManagedCalls();

                // Assert: the same hits as the managed trees, and the same from the flat and the dynamic tree
                var totals = new long[8];
                for (int q = 0; q < QueryCount; q++)
                {
                    var expected = new[]
                    {
                        ManagedFlat(flatSpheresManaged, boxVolumes[q]), ManagedDynamic(dynamicSpheresManaged, boxVolumes[q]),
                        ManagedFlat(flatSpheresManaged, frusta[q]), ManagedDynamic(dynamicSpheresManaged, frusta[q]),
                        ManagedFlat(flatBoxesManaged, boxVolumes[q]), ManagedDynamic(dynamicBoxesManaged, boxVolumes[q]),
                        ManagedFlat(flatBoxesManaged, frusta[q]), ManagedDynamic(dynamicBoxesManaged, frusta[q]),
                    };
                    for (int k = 0; k < 8; k++)
                    {
                        HitSum actual = results[8 * q + k];
                        Assert.That(actual.Count, Is.EqualTo(expected[k].Count), $"hit count of query {q}, case {k}");
                        Assert.That(actual.Sum, Is.EqualTo(expected[k].Sum), $"sum of the hits of query {q}, case {k}");
                        totals[k] += actual.Count;
                    }
                    for (int k = 0; k < 8; k += 2)
                    {
                        Assert.That(results[8 * q + k + 1].Count, Is.EqualTo(results[8 * q + k].Count), $"flat and dynamic hit count of query {q}, case {k}");
                        Assert.That(results[8 * q + k + 1].Sum, Is.EqualTo(results[8 * q + k].Sum), $"flat and dynamic hits of query {q}, case {k}");
                    }
                    Assert.That(firstHitCalls[q], Is.EqualTo(results[8 * q].Count == 0 ? 0 : 1), $"visitor calls of the stopped query {q}");
                }
                for (int k = 0; k < 8; k++)
                    Assert.That(totals[k], Is.GreaterThan(QueryCount), $"few hits in case {k}; the comparison proves little");
            }
            finally
            {
                flatSpheres.Dispose(); dynamicSpheres.Dispose(); flatBoxes.Dispose(); dynamicBoxes.Dispose();
                nBoxVolumes.Dispose(); nFrusta.Dispose(); results.Dispose(); firstHitCalls.Dispose();
            }
        }

        [Test]
        public void PrimitiveVolumeJob_WithBoxVolumes_MatchesManagedQueries()
        {
            // Arrange: trees of boxes, and a flat tree of boxes and capsules
            var rng = new Random(Seed + 7);
            Aabb[] boxes = RandomAabbs(rng, 1000);
            Capsule[] capsules = RandomCapsules(rng, 500);
            var queries = new Aabb[QueryCount];
            for (int q = 0; q < QueryCount; q++)
            {
                double3 c = RandomPoint(rng, Extent);
                double3 h = 5_000.0 + (RandomPoint(rng, 1) + 1.0) * 25_000.0;
                queries[q] = new Aabb(c.x - h.x, c.y - h.y, c.z - h.z, c.x + h.x, c.y + h.y, c.z + h.z);
            }
            var flatManaged = new FlatPrimitiveBvh<Aabb, AabbOps>();
            flatManaged.Build(boxes);
            var dynamicManaged = new DynamicPrimitiveTree<Aabb, AabbOps>(4, marginAbsolute: 50);
            var mixedManaged = new FlatMixedBvh();
            mixedManaged.Build(boxes: boxes, capsules: capsules);

            var flat = new NativeFlatPrimitiveBvh<Aabb, ProbedOps<Aabb, AabbOps>>(boxes.Length, Allocator.TempJob);
            var dynamic = new NativeDynamicPrimitiveTree<Aabb, ProbedOps<Aabb, AabbOps>>(4, Allocator.TempJob, marginAbsolute: 50);
            var mixed = new NativeFlatMixedBvh(boxes.Length, Allocator.TempJob);
            var nQueries = new NativeArray<Aabb>(queries, Allocator.TempJob);
            var results = new NativeArray<HitSum>(3 * QueryCount, Allocator.TempJob);
            try
            {
                flat.Build(boxes);
                mixed.Build(boxes: boxes, capsules: capsules);
                for (int i = 0; i < boxes.Length; i++)
                {
                    dynamicManaged.CreateProxy(boxes[i], i);
                    dynamic.CreateProxy(boxes[i], i);
                }
                ManagedCallCounter.Reset(); // building on the main thread called the probed ops

                // Act
                new PrimitiveVolumeJob { Flat = flat, Dynamic = dynamic, Mixed = mixed, Queries = nQueries, Results = results }.Schedule().Complete();
                AssertNoManagedCalls();

                // Assert
                var totals = new long[3];
                for (int q = 0; q < QueryCount; q++)
                {
                    var volume = new PrimitiveVolume<Aabb, AabbOps>(queries[q]);
                    var mixedHits = new HitSum();
                    mixedManaged.QueryOverlaps(queries[q], ref mixedHits);
                    var expected = new[] { ManagedFlat(flatManaged, volume), ManagedDynamic(dynamicManaged, volume), mixedHits };
                    for (int k = 0; k < 3; k++)
                    {
                        HitSum actual = results[3 * q + k];
                        Assert.That(actual.Count, Is.EqualTo(expected[k].Count), $"hit count of volume {q}, case {k}");
                        Assert.That(actual.Sum, Is.EqualTo(expected[k].Sum), $"sum of the hits of volume {q}, case {k}");
                        totals[k] += actual.Count;
                    }
                    Assert.That(results[3 * q + 1].Count, Is.EqualTo(results[3 * q].Count), $"flat and dynamic hit count of volume {q}");
                    Assert.That(results[3 * q + 1].Sum, Is.EqualTo(results[3 * q].Sum), $"flat and dynamic hits of volume {q}");
                }
                for (int k = 0; k < 3; k++)
                    Assert.That(totals[k], Is.GreaterThan(QueryCount), $"few hits in case {k}; the comparison proves little");
            }
            finally
            {
                flat.Dispose(); dynamic.Dispose(); mixed.Dispose(); nQueries.Dispose(); results.Dispose();
            }
        }

        [Test]
        public void ReadyMadeVolumeJob_MatchesManagedQueries()
        {
            // Arrange: trees of spheres, axis-aligned boxes, oriented boxes and capsules
            var rng = new Random(Seed + 8);
            Aabb[] boxes = RandomAabbs(rng, 375);
            Capsule[] capsules = RandomCapsules(rng, 375);
            Sphere4[] spheres = Array.ConvertAll(RandomCapsules(rng, 375), c => new Sphere4(c.AX, c.AY, c.AZ, c.R));
            var turned = new Obb[375];
            for (int i = 0; i < turned.Length; i++)
            {
                double3 c = RandomPoint(rng, Extent), u = RandomPoint(rng, 1), v = RandomPoint(rng, 1), h = 100.0 + (RandomPoint(rng, 1) + 1.0) * 3_000.0;
                turned[i] = new Obb(c.x, c.y, c.z, u.x, u.y, u.z, v.x, v.y, v.z, h.x, h.y, h.z);
            }
            var frusta = new FrustumVolume[QueryCount];
            var obbs = new ObbVolume[QueryCount];
            var cones = new ConeVolume[QueryCount];
            for (int q = 0; q < QueryCount; q++)
            {
                double3 c = RandomPoint(rng, Extent), d = RandomPoint(rng, 1), u = RandomPoint(rng, 1);
                frusta[q] = FrustumVolume.Perspective(c.x, c.y, c.z, d.x, d.y, d.z, u.x, u.y, u.z, 1.0, 1.5, 100, 80_000);
                obbs[q] = new ObbVolume(c.x, c.y, c.z, d.x, d.y, d.z, u.x, u.y, u.z, 40_000, 30_000, 20_000);
                cones[q] = new ConeVolume(c.x, c.y, c.z, d.x, d.y, d.z, 80_000, 0.5);
            }
            var managed = new FlatMixedBvh();
            managed.Build(spheres, boxes, capsules, obbs: turned);

            var flat = new NativeFlatMixedBvh(16, Allocator.TempJob);
            var dynamic = new NativeDynamicMixedTree(4, Allocator.TempJob, marginAbsolute: 50);
            var nFrusta = new NativeArray<FrustumVolume>(frusta, Allocator.TempJob);
            var nObbs = new NativeArray<ObbVolume>(obbs, Allocator.TempJob);
            var nCones = new NativeArray<ConeVolume>(cones, Allocator.TempJob);
            var results = new NativeArray<HitSum>(6 * QueryCount, Allocator.TempJob);
            try
            {
                // the user data of a proxy is the id of its primitive in the flat tree, so that the hits are the same
                flat.Build(spheres, boxes, capsules, obbs: turned);
                for (int i = 0; i < spheres.Length; i++) dynamic.CreateProxy(spheres[i], new PrimitiveId(PrimitiveType.Sphere, i).Value);
                for (int i = 0; i < boxes.Length; i++) dynamic.CreateProxy(boxes[i], new PrimitiveId(PrimitiveType.Aabb, i).Value);
                for (int i = 0; i < capsules.Length; i++) dynamic.CreateProxy(capsules[i], new PrimitiveId(PrimitiveType.Capsule, i).Value);
                for (int i = 0; i < turned.Length; i++) dynamic.CreateProxy(turned[i], new PrimitiveId(PrimitiveType.Obb, i).Value);

                // Act
                new ReadyMadeVolumeJob { Flat = flat, Dynamic = dynamic, Frusta = nFrusta, Obbs = nObbs, Cones = nCones, Results = results }.Schedule().Complete();

                // Assert
                var totals = new long[3];
                for (int q = 0; q < QueryCount; q++)
                {
                    var expected = new HitSum[3];
                    managed.Query(ref frusta[q], ref expected[0]);
                    managed.Query(ref obbs[q], ref expected[1]);
                    managed.Query(ref cones[q], ref expected[2]);
                    for (int k = 0; k < 6; k++)
                    {
                        HitSum actual = results[6 * q + k];
                        Assert.That(actual.Count, Is.EqualTo(expected[k % 3].Count), $"hit count of volume {q}, case {k}");
                        Assert.That(actual.Sum, Is.EqualTo(expected[k % 3].Sum), $"sum of the hits of volume {q}, case {k}");
                        if (k < 3) totals[k] += actual.Count;
                    }
                }
                for (int k = 0; k < 3; k++)
                    Assert.That(totals[k], Is.GreaterThan(QueryCount), $"few hits in case {k}; the comparison proves little");
            }
            finally
            {
                flat.Dispose(); dynamic.Dispose(); nFrusta.Dispose(); nObbs.Dispose(); nCones.Dispose(); results.Dispose();
            }
        }

        [Test]
        public void JobSafety_GuardsTheTreeAndTheContainersInItsOps()
        {
#if !ENABLE_UNITY_COLLECTIONS_CHECKS
            Assert.Ignore("Needs Unity's collection checks");
#else
            // Arrange: a tree over index triples whose ops, set after construction, read a vertex buffer
            var vertices = new NativeArray<double3>(new[] { new double3(0, 0, 0), new double3(100, 0, 0), new double3(0, 0, 100), new double3(100, 0, 100) }, Allocator.TempJob);
            var nInput = new NativeArray<int3>(new[] { new int3(0, 1, 2), new int3(1, 3, 2) }, Allocator.TempJob);
            var nQueries = new NativeArray<Sphere4>(new[] { new Sphere4(50, 0, 50, 10) }, Allocator.TempJob);
            var hits = new NativeStream(1, Allocator.TempJob);
            var tree = new NativeFlatPrimitiveBvh<int3, ProbedOps<int3, IndexedTriangleOps>>(2, Allocator.TempJob);
            tree.Ops = new ProbedOps<int3, IndexedTriangleOps> { Inner = new IndexedTriangleOps { Vertices = vertices } };
            try
            {
                new FlatBvhBuildJob<int3, ProbedOps<int3, IndexedTriangleOps>> { Tree = tree, Input = nInput }.Schedule().Complete();
                JobHandle query = new FlatBvhQuerySpheresJob<int3, ProbedOps<int3, IndexedTriangleOps>> { Tree = tree, Queries = nQueries, Hits = hits.AsWriter() }.Schedule(1, 1);
                try
                {
                    // Act and assert: writers of the vertex buffer or of the tree conflict with the running query
                    Assert.Throws<InvalidOperationException>(() => new WriteVerticesJob { Vertices = vertices }.Schedule(), "a job wrote the ops' vertex buffer while a query read it");
                    Assert.Throws<InvalidOperationException>(() => new FlatBvhBuildJob<int3, ProbedOps<int3, IndexedTriangleOps>> { Tree = tree, Input = nInput }.Schedule(), "a job rebuilt the tree while a query read it");
                }
                finally
                {
                    query.Complete();
                }
                AssertNoManagedCalls();
                NativeStream.Reader reader = hits.AsReader();
                Assert.That(ReadInts(ref reader, 0), Is.EquivalentTo(new[] { 0, 1 }), "the query should touch both triangles");

                // Once the query is complete, both may run
                new WriteVerticesJob { Vertices = vertices }.Schedule().Complete();
                new FlatBvhBuildJob<int3, ProbedOps<int3, IndexedTriangleOps>> { Tree = tree, Input = nInput }.Schedule().Complete();
            }
            finally
            {
                tree.Dispose(); vertices.Dispose(); nInput.Dispose(); nQueries.Dispose(); hits.Dispose();
            }
#endif
        }

        [Test]
        public void NativeTrees_RejectBadInputIndicesAndDeadProxies()
        {
#if !ENABLE_UNITY_COLLECTIONS_CHECKS
            Assert.Ignore("Needs Unity's collection checks");
#else
            var box = new Aabb(0, 0, 0, 1, 1, 1);
            var flat = new NativeFlatPrimitiveBvh<Aabb, AabbOps>(2, Allocator.Temp);
            var dynamic = new NativeDynamicPrimitiveTree<Aabb, AabbOps>(4, Allocator.Temp);
            try
            {
                flat.Build(new ReadOnlySpan<Aabb>(new[] { box, box }));
                Assert.That(flat.Get(1).Equals(box));
                Assert.Throws<ArgumentOutOfRangeException>(() => flat.Get(2));
                Assert.Throws<ArgumentOutOfRangeException>(() => flat.Get(-1));
                Assert.Throws<ArgumentOutOfRangeException>(() => flat.Set(2, box));

                int live = dynamic.CreateProxy(box, 7), dead = dynamic.CreateProxy(box, 8);
                dynamic.DestroyProxy(dead);
                Assert.That(dynamic.IsProxy(live), Is.True);
                Assert.That(dynamic.GetUserData(live), Is.EqualTo(7));
                foreach (int id in new[] { dead, -1, dynamic.Capacity })
                {
                    Assert.That(dynamic.IsProxy(id), Is.False, $"id {id}");
                    Assert.Throws<ArgumentException>(() => dynamic.DestroyProxy(id), $"DestroyProxy({id})");
                    Assert.Throws<ArgumentException>(() => dynamic.MoveProxy(id, box), $"MoveProxy({id})");
                    Assert.Throws<ArgumentException>(() => dynamic.GetUserData(id), $"GetUserData({id})");
                }
                Assert.Throws<ArgumentOutOfRangeException>(() => dynamic.Reserve(int.MaxValue));
                Assert.That(dynamic.Validate(), Is.EqualTo(1), "a rejected call changed the tree");
            }
            finally
            {
                flat.Dispose(); dynamic.Dispose();
            }
#endif
        }

        [Test]
        public void NativeMixedTrees_RejectBadInputIndicesAndDeadProxies()
        {
#if !ENABLE_UNITY_COLLECTIONS_CHECKS
            Assert.Ignore("Needs Unity's collection checks");
#else
            var box = new Aabb(0, 0, 0, 1, 1, 1);
            var sphere = new Sphere4(0, 0, 0, 1);
            var flat = new NativeFlatMixedBvh(2, Allocator.Temp);
            var dynamic = new NativeDynamicMixedTree(4, Allocator.Temp);
            try
            {
                flat.Build(new ReadOnlySpan<Sphere4>(new[] { sphere }), new ReadOnlySpan<Aabb>(new[] { box, box }));
                Assert.That(flat.GetAabb(1).Equals(box));
                Assert.Throws<ArgumentOutOfRangeException>(() => flat.GetAabb(2));
                Assert.Throws<ArgumentOutOfRangeException>(() => flat.GetSphere(1), "the index of a box as that of a sphere");
                Assert.Throws<ArgumentOutOfRangeException>(() => flat.GetObb(0), "a type the tree does not have");
                Assert.Throws<ArgumentOutOfRangeException>(() => flat.Set(-1, box));

                int live = dynamic.CreateProxy(box, 7), dead = dynamic.CreateProxy(sphere, 8);
                dynamic.DestroyProxy(dead);
                Assert.That(dynamic.GetAabb(live).Equals(box));
                Assert.Throws<ArgumentException>(() => dynamic.GetSphere(live), "a box read as a sphere");
                foreach (int id in new[] { dead, -1, dynamic.Capacity })
                {
                    Assert.That(dynamic.IsProxy(id), Is.False, $"id {id}");
                    Assert.Throws<ArgumentException>(() => dynamic.DestroyProxy(id), $"DestroyProxy({id})");
                    Assert.Throws<ArgumentException>(() => dynamic.MoveProxy(id, sphere), $"MoveProxy({id})");
                    Assert.Throws<ArgumentException>(() => dynamic.TypeOf(id), $"TypeOf({id})");
                }
                Assert.Throws<ArgumentOutOfRangeException>(() => dynamic.Reserve(int.MaxValue));
                Assert.That(dynamic.Validate(), Is.EqualTo(1), "a rejected call changed the tree");
                Assert.That(dynamic.CountOf(PrimitiveType.Sphere), Is.Zero);
            }
            finally
            {
                flat.Dispose(); dynamic.Dispose();
            }
#endif
        }

        [Test]
        public void NativeTrees_DisposeWithJobHandle_AfterTheirQueryJobs()
        {
            // Arrange
            var rng = new Random(Seed + 4);
            Aabb[] boxes = RandomAabbs(rng, 200);
            var flat = new NativeFlatPrimitiveBvh<Aabb, ProbedOps<Aabb, AabbOps>>(boxes.Length, Allocator.TempJob);
            var dynamic = new NativeDynamicPrimitiveTree<Aabb, ProbedOps<Aabb, AabbOps>>(4, Allocator.TempJob);
            var nBoxes = new NativeArray<Aabb>(boxes, Allocator.TempJob);
            var userData = new NativeArray<int>(boxes.Length, Allocator.TempJob);
            var ids = new NativeArray<int>(boxes.Length, Allocator.TempJob);
            var nQueries = new NativeArray<Sphere4>(new[] { new Sphere4(0, 0, 0, Extent) }, Allocator.TempJob);
            var flatHits = new NativeStream(1, Allocator.TempJob);
            var dynamicHits = new NativeStream(1, Allocator.TempJob);
            try
            {
                // Act: schedule build, query and dispose without completing in between
                JobHandle h = new FlatBvhBuildJob<Aabb, ProbedOps<Aabb, AabbOps>> { Tree = flat, Input = nBoxes }.Schedule();
                h = new FlatBvhQuerySpheresJob<Aabb, ProbedOps<Aabb, AabbOps>> { Tree = flat, Queries = nQueries, Hits = flatHits.AsWriter() }.Schedule(1, 1, h);
                JobHandle flatDisposed = flat.Dispose(h);
                h = new DynamicTreeCreateJob<Aabb, ProbedOps<Aabb, AabbOps>> { Tree = dynamic, Primitives = nBoxes, UserData = userData, Ids = ids }.Schedule();
                h = new DynamicTreeQuerySpheresJob<Aabb, ProbedOps<Aabb, AabbOps>> { Tree = dynamic, Queries = nQueries, Hits = dynamicHits.AsWriter() }.Schedule(1, 1, h);
                JobHandle dynamicDisposed = dynamic.Dispose(h);

                // Assert: the trees count as disposed at once, and the jobs still ran on them
                Assert.That(flat.IsCreated, Is.False);
                Assert.That(dynamic.IsCreated, Is.False);
                JobHandle.CombineDependencies(flatDisposed, dynamicDisposed).Complete();
                AssertNoManagedCalls();
                NativeStream.Reader flatReader = flatHits.AsReader(), dynamicReader = dynamicHits.AsReader();
                Assert.That(ReadInts(ref flatReader, 0).Count, Is.GreaterThan(0), "the flat query found nothing");
                Assert.That(ReadInts(ref dynamicReader, 0).Count, Is.GreaterThan(0), "the dynamic query found nothing");
            }
            finally
            {
                nBoxes.Dispose(); userData.Dispose(); ids.Dispose(); nQueries.Dispose(); flatHits.Dispose(); dynamicHits.Dispose();
            }
        }

        [Test]
        public void NativeDynamicPrimitiveTree_Reserve_GrowsOnceForTheReservedProxies()
        {
            // Arrange
            const int count = 500;
            var rng = new Random(Seed + 5);
            Aabb[] boxes = RandomAabbs(rng, count);
            var tree = new NativeDynamicPrimitiveTree<Aabb, AabbOps>(4, Allocator.Temp);
            try
            {
                // Act
                tree.Reserve(count);
                int capacity = tree.Capacity;
                var ids = new int[count];
                for (int i = 0; i < count; i++) ids[i] = tree.CreateProxy(boxes[i], i);

                // Assert
                Assert.That(capacity, Is.GreaterThanOrEqualTo(2 * count));
                Assert.That(tree.Capacity, Is.EqualTo(capacity), "creating the reserved proxies grew the tree again");
                Assert.That(tree.Nodes.Length, Is.EqualTo(capacity));
                Assert.That(tree.Validate(), Is.EqualTo(count));
                for (int i = 0; i < count; i++)
                {
                    Assert.That(tree.Primitives[ids[i]].Equals(boxes[i]), $"stored box of proxy {i}");
                    Assert.That(tree.GetUserData(ids[i]), Is.EqualTo(i));
                }
            }
            finally
            {
                tree.Dispose();
            }
        }

        private static void AssertSameTree<T, TOps, TMOps>(in NativeFlatPrimitiveBvh<T, TOps> tree, FlatPrimitiveBvh<T, TMOps> managed)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T> where TMOps : struct, IPrimitiveOps<T>
        {
            Assert.That(tree.Count, Is.EqualTo(managed.Count));
            Assert.That(tree.NodeCount, Is.EqualTo(managed.NodeCount));
            NativeArray<FlatBvhNode>.ReadOnly nodes = tree.Nodes;
            for (int i = 0; i < nodes.Length; i++)
            {
                FlatBvhNode a = nodes[i], b = managed.Nodes[i];
                Assert.That(a.Start == b.Start && a.Count == b.Count && a.BuildArea.Equals(b.BuildArea) && SameBox(a.Box, b.Box), $"node {i} differs");
            }
            NativeArray<int>.ReadOnly leafToInput = tree.LeafToInput, inputToLeaf = tree.InputToLeaf;
            NativeArray<T>.ReadOnly prims = tree.Primitives;
            for (int k = 0; k < leafToInput.Length; k++)
            {
                Assert.That(leafToInput[k], Is.EqualTo(managed.LeafToInput[k]), $"leafToInput[{k}]");
                Assert.That(inputToLeaf[leafToInput[k]], Is.EqualTo(k), $"inputToLeaf[{leafToInput[k]}]");
                Assert.That(prims[k].Equals(managed.Primitives[k]), $"primitive {k} differs");
            }
        }

        private static void AssertNoManagedCalls() =>
            Assert.That(ManagedCallCounter.Count, Is.Zero, "geometry calls ran as managed code: a job was not compiled with Burst");

        private static Aabb[] RandomAabbs(Random rng, int count)
        {
            var result = new Aabb[count];
            for (int i = 0; i < count; i++)
            {
                double3 c = RandomPoint(rng, Extent);
                double hx = 10 + rng.NextDouble() * 6_000, hy = 10 + rng.NextDouble() * 6_000, hz = 10 + rng.NextDouble() * 6_000;
                result[i] = new Aabb(c.x - hx, c.y - hy, c.z - hz, c.x + hx, c.y + hy, c.z + hz);
            }
            return result;
        }

        private static Capsule[] RandomCapsules(Random rng, int count)
        {
            var result = new Capsule[count];
            for (int i = 0; i < count; i++)
            {
                double3 a = RandomPoint(rng, Extent), d = RandomPoint(rng, 6_000);
                result[i] = new Capsule(a.x, a.y, a.z, a.x + d.x, a.y + d.y, a.z + d.z, 500 + rng.NextDouble() * 4_000);
            }
            return result;
        }

        /// <summary>A perspective frustum with the eye inside the scene and a random view direction.</summary>
        private static PlaneCullingVolume RandomFrustum(Random rng)
        {
            double3 eye = RandomPoint(rng, Extent);
            double3 forward = math.normalize(RandomPoint(rng, 1));
            double3 right = math.normalize(math.cross(forward, RandomPoint(rng, 1)));
            double3 up = math.cross(right, forward);
            double near = 100 + rng.NextDouble() * 2_000, far = near + 5e4 + rng.NextDouble() * 1e5;
            double tanH = 0.3 + rng.NextDouble() * 0.6, tanV = 0.2 + rng.NextDouble() * 0.5;
            return new PlaneCullingVolume
            {
                P0 = Plane(forward, eye + forward * near), P1 = Plane(-forward, eye + forward * far),
                P2 = Plane(forward * tanH + right, eye), P3 = Plane(forward * tanH - right, eye),
                P4 = Plane(forward * tanV + up, eye), P5 = Plane(forward * tanV - up, eye),
            };
        }

        /// <summary>The plane through the point, as (unit normal, d); the normal points to the inside.</summary>
        private static double4 Plane(double3 normal, double3 point)
        {
            double3 n = math.normalize(normal);
            return new double4(n, -math.dot(n, point));
        }

        private static HitSum ManagedFlat<T, TOps, TQ>(FlatPrimitiveBvh<T, TOps> tree, TQ volume)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T> where TQ : struct, IVolumeQuery<T>
        {
            var sum = new HitSum();
            tree.Query(ref volume, ref sum);
            return sum;
        }

        private static HitSum ManagedDynamic<T, TOps, TQ>(DynamicPrimitiveTree<T, TOps> tree, TQ volume)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T> where TQ : struct, IVolumeQuery<T>
        {
            var sum = new HitSum();
            tree.Query(ref volume, ref sum);
            return sum;
        }

        private static Aabb Moved(Aabb box, double3 d) =>
            new Aabb(box.MinX + d.x, box.MinY + d.y, box.MinZ + d.z, box.MaxX + d.x, box.MaxY + d.y, box.MaxZ + d.z);

        private static List<int> ReadInts(ref NativeStream.Reader reader, int index)
        {
            var list = new List<int>();
            int count = reader.BeginForEachIndex(index);
            for (int k = 0; k < count; k++) list.Add(reader.Read<int>());
            reader.EndForEachIndex();
            return list;
        }

        private static double3 RandomPoint(Random rng, double extent) =>
            new double3((rng.NextDouble() * 2 - 1) * extent, (rng.NextDouble() * 2 - 1) * extent, (rng.NextDouble() * 2 - 1) * extent);

        private static bool SameBox(in Box3 a, in Box3 b) =>
            a.MinX.Equals(b.MinX) && a.MinY.Equals(b.MinY) && a.MinZ.Equals(b.MinZ) &&
            a.MaxX.Equals(b.MaxX) && a.MaxY.Equals(b.MaxY) && a.MaxZ.Equals(b.MaxZ);

        private struct ListVisitor : IHitVisitor
        {
            public List<int> Hits;

            public bool Hit(int index)
            {
                Hits.Add(index);
                return true;
            }
        }
    }

    /// <summary>Sets and reads back primitives, then refits, or refits and maybe rebuilds, all through the tree's methods.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatEditJob : IJob
    {
        public NativeFlatPrimitiveBvh<Aabb, ProbedOps<Aabb, AabbOps>> Tree;
        [ReadOnly] public NativeArray<int> Indices;
        [ReadOnly] public NativeArray<Aabb> Values;
        [WriteOnly] public NativeArray<Aabb> Got;
        /// <summary>Degradation, SAH cost and 1 if RefitOrRebuild rebuilt.</summary>
        [WriteOnly] public NativeArray<double> Stats;
        public bool MayRebuild;
        public double Threshold;

        public void Execute()
        {
            for (int k = 0; k < Indices.Length; k++)
            {
                Tree.Set(Indices[k], Values[k]);
                Got[k] = Tree.Get(Indices[k]);
            }
            bool rebuilt = false;
            if (MayRebuild) rebuilt = Tree.RefitOrRebuild(Threshold);
            else Tree.Refit();
            Stats[0] = Tree.Degradation;
            Stats[1] = Tree.SahCost;
            Stats[2] = rebuilt ? 1 : 0;
        }
    }

    /// <summary>
    /// Builds an empty tree, updates it with empty input, builds one capsule, updates to two (a length change), updates
    /// to the same two, then back to one; after the builds it records the state and the answer of every query.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct SmallTreeJob : IJob
    {
        public const int ProbeLength = 12, OutputLength = 4 * ProbeLength + 5;

        public NativeFlatPrimitiveBvh<Capsule, ProbedOps<Capsule, CapsuleOps>> Tree;
        [ReadOnly] public NativeArray<Capsule> One, Two;
        [WriteOnly] public NativeArray<double> Out;

        public void Execute()
        {
            int o = 0;
            Tree.Build(default(ReadOnlySpan<Capsule>));
            Probe(ref o);
            Out[o++] = Tree.Update(default(ReadOnlySpan<Capsule>)) ? 1 : 0;
            Out[o++] = Tree.RefitOrRebuild() ? 1 : 0;
            Tree.Build(One);
            Probe(ref o);
            Out[o++] = Tree.Update(Two) ? 1 : 0;
            Probe(ref o);
            Out[o++] = Tree.Update(Two) ? 1 : 0;
            Out[o++] = Tree.Update(One) ? 1 : 0;
            Probe(ref o);
        }

        private void Probe(ref int o)
        {
            Out[o++] = Tree.Count;
            Out[o++] = Tree.NodeCount;
            Out[o++] = Tree.Rebuilds;
            Out[o++] = Tree.Degradation;
            Out[o++] = Tree.SahCost;
            Out[o++] = Tree.RayCastClosest(new RayQuery(-1e5, 0, 0, 1, 0, 0), 1e7, out double t);
            Out[o++] = t;
            Out[o++] = Tree.Nearest(0, 0, 0, out double d);
            Out[o++] = d;
            var count = new CountVisitor();
            Tree.QuerySphere(0, 0, 0, 1e4, ref count);
            Out[o++] = count.Count;
            count = default;
            Tree.QueryPoint(0, 0, 0, ref count);
            Out[o++] = count.Count;
            count = default;
            Tree.ForEachOverlappingPair(ref count);
            Out[o++] = count.Count;
        }

        /// <summary>The managed counterpart of <see cref="Probe"/>.</summary>
        public static void Probe(FlatPrimitiveBvh<Capsule, CapsuleOps> tree, List<double> output)
        {
            output.Add(tree.Count);
            output.Add(tree.NodeCount);
            output.Add(tree.Rebuilds);
            output.Add(tree.Degradation);
            output.Add(FlatBvh.SahCost(tree.Nodes));
            output.Add(tree.RayCastClosest(new RayQuery(-1e5, 0, 0, 1, 0, 0), 1e7, out double t));
            output.Add(t);
            output.Add(tree.Nearest(0, 0, 0, out double d));
            output.Add(d);
            var count = new CountVisitor();
            tree.QuerySphere(0, 0, 0, 1e4, ref count);
            output.Add(count.Count);
            count = default;
            tree.QueryPoint(0, 0, 0, ref count);
            output.Add(count.Count);
            count = default;
            tree.ForEachOverlappingPair(ref count);
            output.Add(count.Count);
        }

        /// <summary>Names output <paramref name="i"/> for failure messages.</summary>
        public static string Label(int i)
        {
            string[] probe = { "count", "node count", "rebuilds", "degradation", "SAH cost", "ray hit", "ray distance", "nearest", "nearest distance", "sphere hits", "point hits", "pairs" };
            string[] steps = { "after empty build", "Update(empty)", "RefitOrRebuild", "after Build(one)", "Update(two)", "after Update(two)", "Update(two) again", "Update(one)", "after Update(one)" };
            int[] lengths = { ProbeLength, 1, 1, ProbeLength, 1, ProbeLength, 1, 1, ProbeLength };
            for (int s = 0; s < steps.Length; s++)
            {
                if (i < lengths[s]) return lengths[s] == 1 ? steps[s] : $"{probe[i]} {steps[s]}";
                i -= lengths[s];
            }
            return "beyond the script";
        }
    }

    /// <summary>
    /// The README's pattern for your own job: counts the boxes each sphere overlaps with <see cref="CountVisitor"/>, and
    /// records the first hit with a visitor that stops the traversal at once.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct CountOverlapsJob : IJobParallelFor
    {
        [ReadOnly] public NativeFlatPrimitiveBvh<Aabb, ProbedOps<Aabb, AabbOps>> Tree;
        [ReadOnly] public NativeArray<Sphere4> Queries;
        [WriteOnly] public NativeArray<int> Counts;
        /// <summary>The first hit and the number of visitor calls, which must be 1 after a hit.</summary>
        [WriteOnly] public NativeArray<int2> FirstHits;

        public void Execute(int index)
        {
            Sphere4 s = Queries[index];
            var count = new CountVisitor();
            Tree.QuerySphere(s.X, s.Y, s.Z, s.R, ref count);
            Counts[index] = count.Count;
            var first = new FirstHitVisitor { Index = -1 };
            Tree.QuerySphere(s.X, s.Y, s.Z, s.R, ref first);
            FirstHits[index] = new int2(first.Index, first.Calls);
        }

        private struct FirstHitVisitor : IHitVisitor
        {
            public int Index, Calls;

            public bool Hit(int index)
            {
                Calls++;
                Index = index;
                return false;
            }
        }
    }

    /// <summary>Appends the user data of every capsule containing each point with <see cref="NativeListHitVisitor"/>, then -1.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct CollectPointHitsJob : IJob
    {
        [ReadOnly] public NativeDynamicPrimitiveTree<Capsule, ProbedOps<Capsule, CapsuleOps>> Tree;
        [ReadOnly] public NativeArray<double3> Points;
        public NativeList<int> Hits;

        public void Execute()
        {
            var visitor = new NativeListHitVisitor { Hits = Hits };
            for (int i = 0; i < Points.Length; i++)
            {
                double3 p = Points[i];
                Tree.QueryPoint(p.x, p.y, p.z, ref visitor);
                Hits.Add(-1);
            }
        }
    }

    /// <summary>
    /// Your own job with your own volumes: queries each kind of native tree with a box and a frustum. Writes eight
    /// results per query: for spheres and then boxes, the box volume and then the frustum, on the flat and then the
    /// dynamic tree. Also counts the calls of a visitor that stops at its first hit.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct VolumeQueryJob : IJob
    {
        [ReadOnly] public NativeFlatSphereBvh FlatSpheres;
        [ReadOnly] public NativeDynamicSphereTree DynamicSpheres;
        [ReadOnly] public NativeFlatPrimitiveBvh<Aabb, AabbOps> FlatBoxes;
        [ReadOnly] public NativeDynamicPrimitiveTree<Aabb, AabbOps> DynamicBoxes;
        [ReadOnly] public NativeArray<BoxVolume> Boxes;
        [ReadOnly] public NativeArray<PlaneCullingVolume> Frusta;
        public NativeArray<HitSum> Results;
        public NativeArray<int> FirstHitCalls;

        public void Execute()
        {
            for (int q = 0; q < Boxes.Length; q++)
            {
                BoxVolume box = Boxes[q];
                PlaneCullingVolume frustum = Frusta[q];
                var sum = new HitSum();
                FlatSpheres.Query(ref box, ref sum);
                Results[8 * q] = sum;
                sum = new HitSum();
                DynamicSpheres.Query(ref box, ref sum);
                Results[8 * q + 1] = sum;
                sum = new HitSum();
                FlatSpheres.Query(ref frustum, ref sum);
                Results[8 * q + 2] = sum;
                sum = new HitSum();
                DynamicSpheres.Query(ref frustum, ref sum);
                Results[8 * q + 3] = sum;
                sum = new HitSum();
                FlatBoxes.Query(ref box, ref sum);
                Results[8 * q + 4] = sum;
                sum = new HitSum();
                DynamicBoxes.Query(ref box, ref sum);
                Results[8 * q + 5] = sum;
                sum = new HitSum();
                FlatBoxes.Query(ref frustum, ref sum);
                Results[8 * q + 6] = sum;
                sum = new HitSum();
                DynamicBoxes.Query(ref frustum, ref sum);
                Results[8 * q + 7] = sum;

                var first = new StopAtFirstHit();
                FlatSpheres.Query(ref box, ref first);
                FirstHitCalls[q] = first.Calls;
            }
        }

        private struct StopAtFirstHit : IHitVisitor
        {
            public int Calls;

            public bool Hit(int index)
            {
                Calls++;
                return false;
            }
        }
    }

    /// <summary>
    /// Box volumes through <see cref="PrimitiveVolume{T, TOps}"/>: on a flat and a dynamic tree of boxes, with the ops
    /// taken from the tree, and as QueryOverlaps on a flat mixed tree. Writes three results per volume, in that order.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct PrimitiveVolumeJob : IJob
    {
        [ReadOnly] public NativeFlatPrimitiveBvh<Aabb, ProbedOps<Aabb, AabbOps>> Flat;
        [ReadOnly] public NativeDynamicPrimitiveTree<Aabb, ProbedOps<Aabb, AabbOps>> Dynamic;
        [ReadOnly] public NativeFlatMixedBvh Mixed;
        [ReadOnly] public NativeArray<Aabb> Queries;
        public NativeArray<HitSum> Results;

        public void Execute()
        {
            for (int q = 0; q < Queries.Length; q++)
            {
                var volume = new PrimitiveVolume<Aabb, ProbedOps<Aabb, AabbOps>>(Queries[q], Flat.Ops);
                var sum = new HitSum();
                Flat.Query(ref volume, ref sum);
                Results[3 * q] = sum;
                sum = new HitSum();
                Dynamic.Query(ref volume, ref sum);
                Results[3 * q + 1] = sum;

                sum = new HitSum();
                Mixed.QueryOverlaps(Queries[q], ref sum);
                Results[3 * q + 2] = sum;
            }
        }
    }

    /// <summary>
    /// Queries mixed trees with a frustum, an oriented box and a cone per index. Writes six results per index: three of
    /// the flat tree in that order, then three of the dynamic one.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct ReadyMadeVolumeJob : IJob
    {
        [ReadOnly] public NativeFlatMixedBvh Flat;
        [ReadOnly] public NativeDynamicMixedTree Dynamic;
        [ReadOnly] public NativeArray<FrustumVolume> Frusta;
        [ReadOnly] public NativeArray<ObbVolume> Obbs;
        [ReadOnly] public NativeArray<ConeVolume> Cones;
        public NativeArray<HitSum> Results;

        public void Execute()
        {
            for (int q = 0; q < Frusta.Length; q++)
            {
                FrustumVolume frustum = Frusta[q];
                ObbVolume obb = Obbs[q];
                ConeVolume cone = Cones[q];
                Write(6 * q, ref frustum);
                Write(6 * q + 1, ref obb);
                Write(6 * q + 2, ref cone);
            }
        }

        private void Write<TQ>(int first, ref TQ volume) where TQ : struct, IMixedVolumeQuery
        {
            var sum = new HitSum();
            Flat.Query(ref volume, ref sum);
            Results[first] = sum;
            sum = new HitSum();
            Dynamic.Query(ref volume, ref sum);
            Results[first + 3] = sum;
        }
    }

    /// <summary>The number of hits and the sum of their indices: equal for equal sets of hits, whatever their order.</summary>
    public struct HitSum : IHitVisitor
    {
        public int Count;
        public long Sum;

        public bool Hit(int index)
        {
            Count++;
            Sum += index;
            return true;
        }
    }

    /// <summary>
    /// A caller-defined volume: a box over spheres and boxes, with the library's exact tests. Calls that run as
    /// managed code are reported to <see cref="ManagedCallCounter"/>.
    /// </summary>
    public struct BoxVolume : IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>
    {
        public Aabb Box;

        public bool MayOverlap(in Box3 nodeBox)
        {
            ManagedCallCounter.Increment();
            return new AabbOps().MayOverlap(Box, nodeBox);
        }

        public bool Overlaps(in Sphere4 item) => Box.OverlapsSphere(item.X, item.Y, item.Z, item.R);
        public bool Overlaps(in Aabb item) => item.Overlaps(Box);
    }

    /// <summary>
    /// A caller-defined volume: the space inside six planes, each (unit normal, d) with the inside where
    /// normal . p + d > 0. An item is reported unless it lies outside one of the planes. Follows the rules of
    /// <see cref="IVolumeQuery{T}"/>, and reports calls that run as managed code to <see cref="ManagedCallCounter"/>.
    /// </summary>
    public struct PlaneCullingVolume : IVolumeQuery<Sphere4>, IVolumeQuery<Aabb>
    {
        public double4 P0, P1, P2, P3, P4, P5;

        // Rejects only a box that is outside a plane. A NaN, from 0 * infinity for an unbounded box, keeps the node.
        public bool MayOverlap(in Box3 nodeBox)
        {
            ManagedCallCounter.Increment();
            return !(Deepest(P0, nodeBox) < 0 || Deepest(P1, nodeBox) < 0 || Deepest(P2, nodeBox) < 0 ||
                     Deepest(P3, nodeBox) < 0 || Deepest(P4, nodeBox) < 0 || Deepest(P5, nodeBox) < 0);
        }

        // Accepts only what it proves, so a NaN sphere fails. The sum can round differently from the node test, so
        // the node test of the sphere's bounds is required too.
        public bool Overlaps(in Sphere4 item) =>
            Within(P0, item) && Within(P1, item) && Within(P2, item) && Within(P3, item) && Within(P4, item) && Within(P5, item) &&
            MayOverlap(new SphereOps().Bounds(item));

        public bool Overlaps(in Aabb item)
        {
            if (!item.IsValid) return false;
            Box3 b = item.ToBox3();
            return Deepest(P0, b) > 0 && Deepest(P1, b) > 0 && Deepest(P2, b) > 0 && Deepest(P3, b) > 0 && Deepest(P4, b) > 0 && Deepest(P5, b) > 0;
        }

        private static double At(in double4 plane, double x, double y, double z) => plane.x * x + plane.y * y + plane.z * z + plane.w;

        /// <summary>The signed distance from the plane of the corner of the box that lies deepest inside.</summary>
        private static double Deepest(in double4 plane, in Box3 b) =>
            At(plane, plane.x >= 0 ? b.MaxX : b.MinX, plane.y >= 0 ? b.MaxY : b.MinY, plane.z >= 0 ? b.MaxZ : b.MinZ);

        private static bool Within(in double4 plane, in Sphere4 s) => At(plane, s.X, s.Y, s.Z) > -s.R;
    }

    /// <summary>Writes every vertex, to conflict with jobs that read the buffer.</summary>
    public struct WriteVerticesJob : IJob
    {
        public NativeArray<double3> Vertices;

        public void Execute()
        {
            for (int i = 0; i < Vertices.Length; i++) Vertices[i] = Vertices[i];
        }
    }
}
