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
    /// Runs the SpanStructures.Unity jobs as Burst code and compares every result with the managed owners
    /// FlatSphereBvh and DynamicSphereTree on the same random input.
    /// </summary>
    public class NativeBvhTests
    {
        private const int N = 2000, QueryCount = 500, Seed = 20261205, KNearest = 32;
        private bool _wasSynchronous;

        [OneTimeSetUp]
        public void CompileBurstSynchronously()
        {
            Assert.That(BurstCompiler.IsEnabled, Is.True, "Enable Jobs > Burst > Enable Compilation");
            // Otherwise the first runs of the package's jobs are managed code while Burst compiles them in the background.
            _wasSynchronous = BurstCompiler.Options.EnableBurstCompileSynchronously;
            BurstCompiler.Options.EnableBurstCompileSynchronously = true;
            using var ranInBurst = new NativeReference<bool>(Allocator.TempJob);
            new BurstProbeJob { RanInBurst = ranInBurst }.Schedule().Complete();
            Assert.That(ranInBurst.Value, Is.True, "jobs ran as managed code although Burst compiles synchronously");
        }

        [OneTimeTearDown]
        public void RestoreBurstOptions() => BurstCompiler.Options.EnableBurstCompileSynchronously = _wasSynchronous;

        [Test]
        public void FlatSphereBvhJobs_OnRandomInput_MatchManagedFlatSphereBvh()
        {
            // Arrange
            var rng = new Random(Seed);
            Sphere4[] input = RandomInput(rng);
            var querySpheres = new Sphere4[QueryCount];
            var points = new double3[QueryCount];
            var rays = new BvhRay[QueryCount];
            for (int q = 0; q < QueryCount; q++)
            {
                querySpheres[q] = RandomSphere(rng, 1e5, 100, 20_000);
                points[q] = RandomPoint(rng, 1e5);
                rays[q] = new BvhRay(RandomPoint(rng, 1e5), math.normalize(RandomPoint(rng, 1)), 1e6);
            }
            querySpheres[0].R = 0;
            querySpheres[1].Y = double.NaN;
            var managed = new FlatSphereBvh();
            managed.Build(input);

            var tree = new NativeFlatSphereBvh(16, Allocator.TempJob); // small capacity: the build job grows the lists
            var nInput = new NativeArray<Sphere4>(input, Allocator.TempJob);
            var nSpheres = new NativeArray<Sphere4>(querySpheres, Allocator.TempJob);
            var nPoints = new NativeArray<double3>(points, Allocator.TempJob);
            var nRays = new NativeArray<BvhRay>(rays, Allocator.TempJob);
            var sphereHits = new NativeStream(QueryCount, Allocator.TempJob);
            var pointHits = new NativeStream(QueryCount, Allocator.TempJob);
            var rayHits = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
            var nearest = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
            var nNearestQueries = new NativeArray<Sphere4>(NearestKQueries(querySpheres), Allocator.TempJob);
            var nearestK = new NativeArray<BvhHit>(QueryCount * KNearest, Allocator.TempJob);
            var pairs = new NativeList<int2>(1024, Allocator.TempJob);
            try
            {
                // Act: one build, then six query jobs that read the tree at the same time
                JobHandle build = new FlatSphereBvhBuildJob { Tree = tree, Input = nInput }.Schedule();
                var handles = new NativeArray<JobHandle>(6, Allocator.Temp);
                handles[0] = new FlatSphereBvhQuerySpheresJob { Tree = tree, Queries = nSpheres, Hits = sphereHits.AsWriter() }.Schedule(QueryCount, 16, build);
                handles[1] = new FlatSphereBvhQueryPointsJob { Tree = tree, Points = nPoints, Hits = pointHits.AsWriter() }.Schedule(QueryCount, 16, build);
                handles[2] = new FlatSphereBvhRayCastJob { Tree = tree, Rays = nRays, Results = rayHits }.Schedule(QueryCount, 16, build);
                handles[3] = new FlatSphereBvhNearestJob { Tree = tree, Points = nPoints, Results = nearest }.Schedule(QueryCount, 16, build);
                handles[4] = new FlatSphereBvhPairsJob { Tree = tree, Pairs = pairs }.Schedule(build);
                handles[5] = new FlatSphereBvhNearestKJob { Tree = tree, Queries = nNearestQueries, K = KNearest, Results = nearestK }.Schedule(QueryCount, 16, build);
                JobHandle.CombineDependencies(handles).Complete();
                handles.Dispose();

                // Assert: the same tree as the managed owner
                AssertSameTree(tree, managed);

                // Assert: every query gives the same answer
                long sphereTotal = 0, pointTotal = 0, rayTotal = 0, nearestKTotal = 0;
                var expectedK = new BvhHit[KNearest];
                NativeStream.Reader sphereReader = sphereHits.AsReader(), pointReader = pointHits.AsReader();
                for (int q = 0; q < QueryCount; q++)
                {
                    Sphere4 s = querySpheres[q];
                    var expected = new ListVisitor { Hits = new List<int>() };
                    managed.QuerySphere(s.X, s.Y, s.Z, s.R, ref expected);
                    List<int> actual = ReadInts(ref sphereReader, q);
                    CollectionAssert.AreEquivalent(expected.Hits, actual, $"sphere query {q}");
                    sphereTotal += actual.Count;

                    double3 p = points[q];
                    expected = new ListVisitor { Hits = new List<int>() };
                    managed.QueryPoint(p.x, p.y, p.z, ref expected);
                    actual = ReadInts(ref pointReader, q);
                    CollectionAssert.AreEquivalent(expected.Hits, actual, $"point query {q}");
                    pointTotal += actual.Count;

                    BvhRay r = rays[q];
                    int hit = managed.RayCastClosest(r.Origin.x, r.Origin.y, r.Origin.z, r.Direction.x, r.Direction.y, r.Direction.z, r.MaxDistance, out double t);
                    Assert.That(rayHits[q].Index, Is.EqualTo(hit), $"ray {q}");
                    Assert.That(rayHits[q].Distance.Equals(t), $"ray {q} distance {rayHits[q].Distance} != {t}");
                    if (hit >= 0) rayTotal++;

                    hit = managed.Nearest(p.x, p.y, p.z, out double d);
                    Assert.That(nearest[q].Index, Is.EqualTo(hit), $"nearest {q}");
                    Assert.That(nearest[q].Distance.Equals(d), $"nearest {q} distance {nearest[q].Distance} != {d}");

                    Sphere4 kq = nNearestQueries[q];
                    int found = managed.NearestK(kq.X, kq.Y, kq.Z, expectedK, kq.R);
                    nearestKTotal += AssertSameNearestK(nearestK, q, KNearest, expectedK, found);
                }
                Assert.That(nearestKTotal, Is.GreaterThan(QueryCount), "k-nearest queries found too few finite distances; the comparison proves nothing");
                var expectedPairs = new PairSetVisitor { Pairs = new HashSet<(int, int)>() };
                managed.ForEachOverlappingPair(ref expectedPairs);
                var actualPairs = new HashSet<(int, int)>();
                for (int k = 0; k < pairs.Length; k++)
                    Assert.That(actualPairs.Add(Ordered(pairs[k].x, pairs[k].y)), $"pair {pairs[k]} reported twice");
                Assert.That(actualPairs.SetEquals(expectedPairs.Pairs), "overlapping pairs differ");

                Assert.That(sphereTotal, Is.GreaterThan(0), "no sphere query hit; the comparison proves nothing");
                Assert.That(pointTotal, Is.GreaterThan(0), "no point query hit; the comparison proves nothing");
                Assert.That(rayTotal, Is.GreaterThan(0), "no ray hit; the comparison proves nothing");
                Assert.That(actualPairs.Count, Is.GreaterThan(0), "no overlapping pair; the comparison proves nothing");
            }
            finally
            {
                tree.Dispose(); nInput.Dispose(); nSpheres.Dispose(); nPoints.Dispose(); nRays.Dispose();
                sphereHits.Dispose(); pointHits.Dispose(); rayHits.Dispose(); nearest.Dispose(); pairs.Dispose();
                nNearestQueries.Dispose(); nearestK.Dispose();
            }
        }

        /// <summary>
        /// Queries for the k-nearest jobs from sphere queries: the same points with four times the radius as the limit,
        /// and no limit for every 7th.
        /// </summary>
        internal static Sphere4[] NearestKQueries(Sphere4[] spheres)
        {
            var queries = new Sphere4[spheres.Length];
            for (int q = 0; q < spheres.Length; q++)
            {
                Sphere4 s = spheres[q];
                queries[q] = new Sphere4(s.X, s.Y, s.Z, q % 7 == 3 ? double.PositiveInfinity : 4 * s.R);
            }
            return queries;
        }

        /// <summary>
        /// Compares the K results of query <paramref name="q"/> with the first <paramref name="found"/> expected hits;
        /// the rest must have index -1 and an infinite distance. Returns the number of hits with a finite distance:
        /// an infinite primitive is at -inf from every point, so it proves little.
        /// </summary>
        internal static int AssertSameNearestK(NativeArray<BvhHit> results, int q, int k, BvhHit[] expected, int found)
        {
            int finite = 0;
            for (int i = 0; i < k; i++)
            {
                BvhHit actual = results[q * k + i];
                if (i >= found)
                {
                    Assert.That(actual.Index, Is.EqualTo(-1), $"k-nearest {q}, unused result {i}");
                    Assert.That(actual.Distance, Is.EqualTo(double.PositiveInfinity), $"k-nearest {q}, unused result {i} distance");
                    continue;
                }
                Assert.That(actual.Index, Is.EqualTo(expected[i].Index), $"k-nearest {q}, result {i}");
                Assert.That(actual.Distance.Equals(expected[i].Distance), $"k-nearest {q}, result {i} distance {actual.Distance} != {expected[i].Distance}");
                if (!double.IsInfinity(actual.Distance)) finite++;
            }
            return finite;
        }

        [Test]
        public void FlatSphereBvhUpdateJob_OverManyFrames_MatchesManagedRefitOrRebuild()
        {
            // Arrange
            var rng = new Random(Seed + 1);
            Sphere4[] input = RandomInput(rng);
            var velocity = new double3[N];
            for (int i = 0; i < N; i++) velocity[i] = RandomPoint(rng, 2_000);
            var managed = new FlatSphereBvh();
            managed.Build(input);
            var tree = new NativeFlatSphereBvh(N, Allocator.TempJob);
            var nInput = new NativeArray<Sphere4>(input, Allocator.TempJob);
            try
            {
                new FlatSphereBvhBuildJob { Tree = tree, Input = nInput }.Schedule().Complete();

                for (int frame = 0; frame < 40; frame++)
                {
                    // Act: move every sphere, then refit or rebuild in both
                    for (int i = 0; i < N; i++)
                    {
                        input[i].X += velocity[i].x; input[i].Y += velocity[i].y; input[i].Z += velocity[i].z;
                        managed.Set(i, input[i]);
                    }
                    nInput.CopyFrom(input);
                    managed.RefitOrRebuild();
                    new FlatSphereBvhUpdateJob { Tree = tree, Input = nInput }.Schedule().Complete();

                    // Assert
                    Assert.That(tree.Rebuilds, Is.EqualTo(managed.Rebuilds), $"rebuilds after frame {frame}");
                    AssertSameTree(tree, managed);
                }
                Assert.That(managed.Rebuilds, Is.GreaterThan(1), "the motion never triggered a rebuild; the comparison proves nothing");
                Assert.That(managed.Rebuilds, Is.LessThan(41), "every frame rebuilt; refits were never compared");
            }
            finally
            {
                tree.Dispose(); nInput.Dispose();
            }
        }

        [Test]
        public void NativeDynamicSphereTree_EditedInBurstJob_MatchesManagedDynamicSphereTree()
        {
            // Arrange
            var rng = new Random(Seed + 2);
            Sphere4[] spheres = RandomInput(rng);
            var moves = new Sphere4[N];
            for (int i = 0; i < N; i++)
            {
                moves[i] = spheres[i];
                double3 d = RandomPoint(rng, i % 3 == 0 ? 20_000 : 5);
                moves[i].X += d.x; moves[i].Y += d.y; moves[i].Z += d.z;
            }
            var querySpheres = new Sphere4[QueryCount];
            var points = new double3[QueryCount];
            var rays = new BvhRay[QueryCount];
            for (int q = 0; q < QueryCount; q++)
            {
                querySpheres[q] = RandomSphere(rng, 1e5, 100, 20_000);
                points[q] = RandomPoint(rng, 1e5);
                rays[q] = new BvhRay(RandomPoint(rng, 1e5), math.normalize(RandomPoint(rng, 1)), 1e6);
            }

            const double margin = 10;
            var managed = new DynamicSphereTree(4, margin);
            var managedIds = new int[N];
            for (int i = 0; i < N; i++)
            {
                managedIds[i] = managed.CreateProxy(spheres[i], i);
                if (i % 2 == 1) managed.MoveProxy(managedIds[i], moves[i]);
            }
            for (int i = 0; i < N; i++) if (i % 5 == 0) managed.DestroyProxy(managedIds[i]);

            var tree = new NativeDynamicSphereTree(4, Allocator.TempJob, margin); // capacity 4: the job grows the tree
            var nSpheres = new NativeArray<Sphere4>(spheres, Allocator.TempJob);
            var nMoves = new NativeArray<Sphere4>(moves, Allocator.TempJob);
            var ids = new NativeList<int>(N, Allocator.TempJob);
            var nQueries = new NativeArray<Sphere4>(querySpheres, Allocator.TempJob);
            var nPoints = new NativeArray<double3>(points, Allocator.TempJob);
            var nRays = new NativeArray<BvhRay>(rays, Allocator.TempJob);
            var sphereHits = new NativeStream(QueryCount, Allocator.TempJob);
            var pointHits = new NativeStream(QueryCount, Allocator.TempJob);
            var rayHits = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
            var nearest = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
            var nNearestQueries = new NativeArray<Sphere4>(NearestKQueries(querySpheres), Allocator.TempJob);
            var nearestK = new NativeArray<BvhHit>(QueryCount * KNearest, Allocator.TempJob);
            var pairs = new NativeList<int2>(1024, Allocator.TempJob);
            try
            {
                // Act: the same edits in a Burst job, then six query jobs that read the tree at the same time
                JobHandle edit = new DynamicSphereTreeEditJob { Tree = tree, Spheres = nSpheres, Moves = nMoves, Ids = ids }.Schedule();
                JobHandle queries = JobHandle.CombineDependencies(
                    new DynamicSphereTreeQuerySpheresJob { Tree = tree, Queries = nQueries, Hits = sphereHits.AsWriter() }.Schedule(QueryCount, 16, edit),
                    new DynamicSphereTreeQueryPointsJob { Tree = tree, Points = nPoints, Hits = pointHits.AsWriter() }.Schedule(QueryCount, 16, edit),
                    new DynamicSphereTreeRayCastJob { Tree = tree, Rays = nRays, Results = rayHits }.Schedule(QueryCount, 16, edit));
                JobHandle.CombineDependencies(
                    new DynamicSphereTreeNearestJob { Tree = tree, Points = nPoints, Results = nearest }.Schedule(QueryCount, 16, edit),
                    new DynamicSphereTreeNearestKJob { Tree = tree, Queries = nNearestQueries, K = KNearest, Results = nearestK }.Schedule(QueryCount, 16, edit),
                    new DynamicSphereTreePairsJob { Tree = tree, Pairs = pairs }.Schedule(edit)).Complete();
                queries.Complete();

                // Assert: same ids and the same structure
                for (int i = 0; i < N; i++) Assert.That(ids[i], Is.EqualTo(managedIds[i]), $"id of proxy {i}");
                Assert.That(tree.Validate(), Is.EqualTo(managed.Validate()));
                Assert.That(tree.Validate(), Is.EqualTo(N - (N + 4) / 5));
                Assert.That(tree.ProxyCount, Is.EqualTo(managed.ProxyCount));
                Assert.That(tree.NodeCount, Is.EqualTo(managed.NodeCount));
                Assert.That(tree.Height, Is.EqualTo(managed.Height));

                // Assert: every query gives the same answer
                long sphereTotal = 0, rayTotal = 0, nearestKTotal = 0;
                var expectedK = new BvhHit[KNearest];
                NativeStream.Reader sphereReader = sphereHits.AsReader(), pointReader = pointHits.AsReader();
                for (int q = 0; q < QueryCount; q++)
                {
                    Sphere4 s = querySpheres[q];
                    var expected = new ListVisitor { Hits = new List<int>() };
                    managed.QuerySphere(s.X, s.Y, s.Z, s.R, ref expected);
                    List<int> actual = ReadInts(ref sphereReader, q);
                    CollectionAssert.AreEquivalent(expected.Hits, actual, $"sphere query {q}");
                    sphereTotal += actual.Count;

                    double3 p = points[q];
                    expected = new ListVisitor { Hits = new List<int>() };
                    managed.QueryPoint(p.x, p.y, p.z, ref expected);
                    CollectionAssert.AreEquivalent(expected.Hits, ReadInts(ref pointReader, q), $"point query {q}");

                    BvhRay r = rays[q];
                    int hit = managed.RayCastClosest(r.Origin.x, r.Origin.y, r.Origin.z, r.Direction.x, r.Direction.y, r.Direction.z, r.MaxDistance, out double t);
                    Assert.That(rayHits[q].Index, Is.EqualTo(hit), $"ray {q}");
                    Assert.That(rayHits[q].Distance.Equals(t), $"ray {q} distance {rayHits[q].Distance} != {t}");
                    if (hit >= 0) rayTotal++;

                    hit = managed.Nearest(p.x, p.y, p.z, out double d);
                    Assert.That(nearest[q].Index, Is.EqualTo(hit), $"nearest {q}");
                    Assert.That(nearest[q].Distance.Equals(d), $"nearest {q} distance {nearest[q].Distance} != {d}");

                    Sphere4 kq = nNearestQueries[q];
                    int found = managed.NearestK(kq.X, kq.Y, kq.Z, expectedK, kq.R);
                    nearestKTotal += AssertSameNearestK(nearestK, q, KNearest, expectedK, found);
                }
                var expectedPairs = new PairSetVisitor { Pairs = new HashSet<(int, int)>() };
                managed.ForEachOverlappingPair(ref expectedPairs);
                var actualPairs = new HashSet<(int, int)>();
                for (int k = 0; k < pairs.Length; k++)
                    Assert.That(actualPairs.Add(Ordered(pairs[k].x, pairs[k].y)), $"pair {pairs[k]} reported twice");
                Assert.That(actualPairs.SetEquals(expectedPairs.Pairs), "overlapping pairs differ");

                Assert.That(sphereTotal, Is.GreaterThan(0), "no sphere query hit; the comparison proves nothing");
                Assert.That(rayTotal, Is.GreaterThan(0), "no ray hit; the comparison proves nothing");
                Assert.That(nearestKTotal, Is.GreaterThan(QueryCount), "k-nearest queries found too few finite distances; the comparison proves nothing");
                Assert.That(actualPairs.Count, Is.GreaterThan(0), "no overlapping pair; the comparison proves nothing");
            }
            finally
            {
                tree.Dispose(); nSpheres.Dispose(); nMoves.Dispose(); ids.Dispose(); nQueries.Dispose(); nPoints.Dispose(); nRays.Dispose();
                sphereHits.Dispose(); pointHits.Dispose(); rayHits.Dispose();
                nearest.Dispose(); nNearestQueries.Dispose(); nearestK.Dispose(); pairs.Dispose();
            }
        }

        [Test]
        public void SphereRayCasts_AnyHitAndFiltered_MatchManaged()
        {
            // Arrange: finite spheres, because an infinite one is hit by every ray
            var rng = new Random(Seed + 3);
            var spheres = new Sphere4[N];
            for (int i = 0; i < N; i++) spheres[i] = RandomSphere(rng, 1e5, 10, 3_000);
            var rays = new BvhRay[QueryCount];
            for (int q = 0; q < QueryCount; q++) rays[q] = new BvhRay(RandomPoint(rng, 1e5), math.normalize(RandomPoint(rng, 1)), 5e4);
            var managed = new FlatSphereBvh();
            managed.Build(spheres);
            var managedDynamic = new DynamicSphereTree(marginAbsolute: 10);
            for (int i = 0; i < N; i++) managedDynamic.CreateProxy(spheres[i], i);

            var flat = new NativeFlatSphereBvh(N, Allocator.TempJob);
            flat.Build(spheres);
            var dynamicTree = new NativeDynamicSphereTree(4, Allocator.TempJob, marginAbsolute: 10);
            for (int i = 0; i < N; i++) dynamicTree.CreateProxy(spheres[i], i);
            var nRays = new NativeArray<BvhRay>(rays, Allocator.TempJob);
            var any = new NativeArray<bool>(QueryCount, Allocator.TempJob);
            var flatHits = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
            var dynamicHits = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
            var filteredAny = new NativeArray<bool2>(QueryCount, Allocator.TempJob);
            try
            {
                // Act
                JobHandle.CombineDependencies(
                    new FlatSphereBvhRayCastAnyJob { Tree = flat, Rays = nRays, Results = any }.Schedule(QueryCount, 16),
                    new FilteredRayCastJob { Flat = flat, Dynamic = dynamicTree, Rays = nRays, FlatHits = flatHits, DynamicHits = dynamicHits, Any = filteredAny }.Schedule(QueryCount, 16)).Complete();

                // Assert
                int hits = 0, misses = 0, changed = 0;
                for (int q = 0; q < QueryCount; q++)
                {
                    RayQuery ray = rays[q].ToRayQuery();
                    double maxT = rays[q].MaxDistance;
                    var filter = new SkipEveryThird();
                    int unfiltered = managed.RayCastClosest(ray, maxT, out _);
                    int hit = managed.RayCastClosest(ray, maxT, ref filter, out double t);
                    Assert.That(any[q], Is.EqualTo(unfiltered >= 0), $"any-hit ray {q}");
                    Assert.That(flatHits[q].Index, Is.EqualTo(hit), $"flat ray {q}");
                    Assert.That(flatHits[q].Distance.Equals(t), $"flat ray {q} distance {flatHits[q].Distance} != {t}");
                    Assert.That(dynamicHits[q].Index, Is.EqualTo(managedDynamic.RayCastClosest(ray, maxT, ref filter, out t)), $"dynamic ray {q}");
                    Assert.That(dynamicHits[q].Distance.Equals(t), $"dynamic ray {q} distance {dynamicHits[q].Distance} != {t}");
                    Assert.That(filteredAny[q].x && filteredAny[q].y, Is.EqualTo(hit >= 0), $"filtered any-hit ray {q}");
                    Assert.That(filteredAny[q].x, Is.EqualTo(filteredAny[q].y), $"filtered any-hit ray {q}");
                    if (unfiltered >= 0) hits++; else misses++;
                    if (unfiltered != hit) changed++;
                }
                Assert.That(hits, Is.GreaterThan(0), "no ray hit; the comparison proves nothing");
                Assert.That(misses, Is.GreaterThan(0), "every ray hit; the comparison proves nothing");
                Assert.That(changed, Is.GreaterThan(0), "the filter changed no result; the comparison proves nothing");
            }
            finally
            {
                flat.Dispose(); dynamicTree.Dispose(); nRays.Dispose(); any.Dispose(); flatHits.Dispose(); dynamicHits.Dispose(); filteredAny.Dispose();
            }
        }

        private static void AssertSameTree(in NativeFlatSphereBvh tree, FlatSphereBvh managed)
        {
            Assert.That(tree.Count, Is.EqualTo(managed.Count));
            Assert.That(tree.NodeCount, Is.EqualTo(managed.NodeCount));
            NativeArray<FlatBvhNode>.ReadOnly nodes = tree.Nodes;
            for (int i = 0; i < nodes.Length; i++)
            {
                FlatBvhNode a = nodes[i], b = managed.Nodes[i];
                Assert.That(a.Start == b.Start && a.Count == b.Count && a.BuildArea.Equals(b.BuildArea) && SameBox(a.Box, b.Box), $"node {i} differs");
            }
            NativeArray<Sphere4>.ReadOnly prims = tree.Primitives;
            NativeArray<int>.ReadOnly leafToInput = tree.LeafToInput;
            for (int k = 0; k < leafToInput.Length; k++)
            {
                Assert.That(leafToInput[k], Is.EqualTo(managed.LeafToInput[k]), $"leafToInput[{k}]");
                Assert.That(SameSphere(prims[k], managed.Primitives[k]), $"primitive {k} differs");
            }
        }

        private static Sphere4[] RandomInput(Random rng)
        {
            var input = new Sphere4[N];
            for (int i = 0; i < N; i++)
            {
                input[i] = RandomSphere(rng, 1e5, 10, 5_000);
                if (i % 97 == 0) input[i].R = -input[i].R;      // R <= 0 never matches
                if (i % 101 == 0) input[i].X = double.NaN;       // non-finite input never matches
                if (i % 103 == 0) input[i].R = double.PositiveInfinity;
            }
            return input;
        }

        private static List<int> ReadInts(ref NativeStream.Reader reader, int index)
        {
            var list = new List<int>();
            int count = reader.BeginForEachIndex(index);
            for (int k = 0; k < count; k++) list.Add(reader.Read<int>());
            reader.EndForEachIndex();
            return list;
        }

        private static Sphere4 RandomSphere(Random rng, double extent, double rMin, double rMax)
        {
            double3 c = RandomPoint(rng, extent);
            return new Sphere4(c.x, c.y, c.z, rMin + rng.NextDouble() * (rMax - rMin));
        }

        private static double3 RandomPoint(Random rng, double extent) =>
            new double3((rng.NextDouble() * 2 - 1) * extent, (rng.NextDouble() * 2 - 1) * extent, (rng.NextDouble() * 2 - 1) * extent);

        private static (int, int) Ordered(int a, int b) => a < b ? (a, b) : (b, a);

        private static bool SameBox(in Box3 a, in Box3 b) =>
            a.MinX.Equals(b.MinX) && a.MinY.Equals(b.MinY) && a.MinZ.Equals(b.MinZ) &&
            a.MaxX.Equals(b.MaxX) && a.MaxY.Equals(b.MaxY) && a.MaxZ.Equals(b.MaxZ);

        private static bool SameSphere(in Sphere4 a, in Sphere4 b) => a.X.Equals(b.X) && a.Y.Equals(b.Y) && a.Z.Equals(b.Z) && a.R.Equals(b.R);

        private struct ListVisitor : IHitVisitor
        {
            public List<int> Hits;

            public bool Hit(int index)
            {
                Hits.Add(index);
                return true;
            }
        }

        private struct PairSetVisitor : IPairVisitor
        {
            public HashSet<(int, int)> Pairs;

            public void Pair(int a, int b) => Assert.That(Pairs.Add(Ordered(a, b)), $"managed pair ({a}, {b}) reported twice");
        }
    }

    /// <summary>
    /// Creates a proxy for every sphere (user data = its index), moving each odd one right after creating it, then
    /// destroys every fifth, in the same order as the managed half of the test. The early moves change the root of the
    /// small tree. Runs as Burst code, including the growth of the native lists.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicSphereTreeEditJob : IJob
    {
        public NativeDynamicSphereTree Tree;
        [ReadOnly] public NativeArray<Sphere4> Spheres;
        [ReadOnly] public NativeArray<Sphere4> Moves;
        public NativeList<int> Ids;

        public void Execute()
        {
            for (int i = 0; i < Spheres.Length; i++)
            {
                Ids.Add(Tree.CreateProxy(Spheres[i], i));
                if (i % 2 == 1) Tree.MoveProxy(Ids[i], Moves[i]);
            }
            for (int i = 0; i < Spheres.Length; i++) if (i % 5 == 0) Tree.DestroyProxy(Ids[i]);
        }
    }

    /// <summary>Ignores every sphere whose index is a multiple of three.</summary>
    public struct SkipEveryThird : IRayFilter
    {
        public bool Accept(int index, double t) => index % 3 != 0;
    }

    /// <summary>Closest and any-hit casts through <see cref="SkipEveryThird"/> over both sphere trees.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FilteredRayCastJob : IJobParallelFor
    {
        [ReadOnly] public NativeFlatSphereBvh Flat;
        [ReadOnly] public NativeDynamicSphereTree Dynamic;
        [ReadOnly] public NativeArray<BvhRay> Rays;
        [WriteOnly] public NativeArray<BvhHit> FlatHits, DynamicHits;
        /// <summary>x: flat tree, y: dynamic tree.</summary>
        [WriteOnly] public NativeArray<bool2> Any;

        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            RayQuery ray = r.ToRayQuery();
            var filter = new SkipEveryThird();
            int hit = Flat.RayCastClosest(ray, r.MaxDistance, ref filter, out double t);
            FlatHits[index] = new BvhHit { Index = hit, Distance = t };
            hit = Dynamic.RayCastClosest(ray, r.MaxDistance, ref filter, out t);
            DynamicHits[index] = new BvhHit { Index = hit, Distance = t };
            Any[index] = new bool2(Flat.RayCastAny(ray, r.MaxDistance, ref filter), Dynamic.RayCastAny(ray, r.MaxDistance, ref filter));
        }
    }

    /// <summary>Reports whether it ran as Burst code. It does not ask for synchronous compilation itself.</summary>
    [BurstCompile]
    public struct BurstProbeJob : IJob
    {
        public NativeReference<bool> RanInBurst;

        public void Execute()
        {
            bool managed = false;
            MarkManaged(ref managed);
            RanInBurst.Value = !managed;
        }

        /// <summary>Burst removes calls to [BurstDiscard] methods.</summary>
        [BurstDiscard]
        private static void MarkManaged(ref bool managed) => managed = true;
    }
}
