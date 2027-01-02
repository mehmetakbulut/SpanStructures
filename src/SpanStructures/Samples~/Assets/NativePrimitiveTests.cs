using System;
using System.Collections.Generic;
using System.Threading;
using BurstSmokeTest.Tests;
using SpanStructures;
using NUnit.Framework;
using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;
using Random = System.Random;

// The tests create the generic jobs inside generic methods, where Burst cannot see the type arguments; naming each
// combination here lets Burst find them. ProbedOps fails the tests if a job runs as managed code.
[assembly: RegisterGenericJobType(typeof(FlatBvhBuildJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhQuerySpheresJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhQueryPointsJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhRayCastJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhRayCastAnyJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhNearestJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhNearestKJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhPairsJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeCreateJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeMoveJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeDestroyJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeQuerySpheresJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeQueryPointsJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeRayCastJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeRayCastAnyJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeNearestJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeNearestKJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreePairsJob<Aabb, ProbedOps<Aabb, AabbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhBuildJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhQuerySpheresJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhQueryPointsJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhRayCastJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhRayCastAnyJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhNearestJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhNearestKJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhPairsJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeCreateJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeMoveJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeDestroyJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeQuerySpheresJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeQueryPointsJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeRayCastJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeRayCastAnyJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeNearestJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeNearestKJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreePairsJob<Obb, ProbedOps<Obb, ObbOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhBuildJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhUpdateJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhQuerySpheresJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhQueryPointsJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhRayCastJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhRayCastAnyJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhNearestJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhNearestKJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhPairsJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeCreateJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeMoveJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeDestroyJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeQuerySpheresJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeQueryPointsJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeRayCastJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeRayCastAnyJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeNearestJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeNearestKJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreePairsJob<Capsule, ProbedOps<Capsule, CapsuleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhBuildJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhQuerySpheresJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhQueryPointsJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhRayCastJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhRayCastAnyJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhNearestJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhNearestKJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhPairsJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeCreateJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeMoveJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeDestroyJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeQuerySpheresJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeQueryPointsJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeRayCastJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeRayCastAnyJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeNearestJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreeNearestKJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(DynamicTreePairsJob<Triangle, ProbedOps<Triangle, TriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhBuildJob<int3, ProbedOps<int3, IndexedTriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhQuerySpheresJob<int3, ProbedOps<int3, IndexedTriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhQueryPointsJob<int3, ProbedOps<int3, IndexedTriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhRayCastJob<int3, ProbedOps<int3, IndexedTriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhRayCastAnyJob<int3, ProbedOps<int3, IndexedTriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhNearestJob<int3, ProbedOps<int3, IndexedTriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhNearestKJob<int3, ProbedOps<int3, IndexedTriangleOps>>))]
[assembly: RegisterGenericJobType(typeof(FlatBvhPairsJob<int3, ProbedOps<int3, IndexedTriangleOps>>))]

namespace BurstSmokeTest.Tests
{
    /// <summary>
    /// Runs the generic SpanStructures.Unity jobs over Aabb, Obb, Capsule, Triangle and an ops type with a vertex buffer as
    /// Burst code, and compares every result with the managed FlatPrimitiveBvh and DynamicPrimitiveTree on the same
    /// input. The native trees use <see cref="ProbedOps{T, TOps}"/>, so each test also proves that no geometry call ran
    /// as managed code. The sphere edit jobs are compared with DynamicSphereTree; for them, as for the sphere jobs in
    /// <see cref="NativeBvhTests"/>, only <see cref="BurstProbeJob"/> shows that jobs run as Burst code.
    /// </summary>
    public class NativePrimitiveTests
    {
        private const int N = 1500, QueryCount = 400, Seed = 20261206, KNearest = 32;
        private const double Extent = 1e5;
        private bool _wasSynchronous;

        [OneTimeSetUp]
        public void CompileBurstSynchronously()
        {
            Assert.That(BurstCompiler.IsEnabled, Is.True, "Enable Jobs > Burst > Enable Compilation");
            _wasSynchronous = BurstCompiler.Options.EnableBurstCompileSynchronously;
            BurstCompiler.Options.EnableBurstCompileSynchronously = true;
            using var ranInBurst = new NativeReference<bool>(Allocator.TempJob);
            new BurstProbeJob { RanInBurst = ranInBurst }.Schedule().Complete();
            Assert.That(ranInBurst.Value, Is.True, "jobs ran as managed code although Burst compiles synchronously");
        }

        [OneTimeTearDown]
        public void RestoreBurstOptions() => BurstCompiler.Options.EnableBurstCompileSynchronously = _wasSynchronous;

        [SetUp]
        public void ResetProbe() => ManagedCallCounter.Reset();

        [Test]
        public void FlatBvhJobs_OverAabbs_MatchFlatPrimitiveBvh()
        {
            Aabb[] input = RandomAabbs(new Random(Seed));
            RunFlat<Aabb, AabbOps, Aabb, AabbOps>(input, default, input, Seed + 10, containsPoints: true, pairs: true);
        }

        [Test]
        public void FlatBvhJobs_OverObbs_MatchFlatPrimitiveBvh()
        {
            Obb[] input = RandomObbs(new Random(Seed + 30));
            RunFlat<Obb, ObbOps, Obb, ObbOps>(input, default, input, Seed + 31, containsPoints: true, pairs: true);
        }

        [Test]
        public void FlatBvhJobs_OverCapsules_MatchFlatPrimitiveBvh()
        {
            Capsule[] input = RandomCapsules(new Random(Seed + 1), withInfinite: true);
            RunFlat<Capsule, CapsuleOps, Capsule, CapsuleOps>(input, default, input, Seed + 11, containsPoints: true, pairs: true);
        }

        [Test]
        public void FlatBvhJobs_OverTriangles_MatchFlatPrimitiveBvh()
        {
            Triangle[] input = RandomTriangles(new Random(Seed + 2));
            RunFlat<Triangle, TriangleOps, Triangle, TriangleOps>(input, default, input, Seed + 12, containsPoints: false, pairs: false);
        }

        [Test]
        public void FlatBvhJobs_WithVertexBufferOps_MatchTrianglesExpandedFromTheBuffer()
        {
            // Arrange: a height field as a vertex buffer plus index triples, and the same triangles expanded
            var rng = new Random(Seed + 3);
            const int side = 30;
            var vertices = new NativeArray<double3>(side * side, Allocator.TempJob);
            for (int j = 0; j < side; j++)
                for (int i = 0; i < side; i++)
                    vertices[j * side + i] = new double3((i * 2.0 / (side - 1) - 1) * Extent, (rng.NextDouble() * 2 - 1) * 2e4, (j * 2.0 / (side - 1) - 1) * Extent);
            var indices = new List<int3>();
            for (int j = 0; j < side - 1; j++)
                for (int i = 0; i < side - 1; i++)
                {
                    int a = j * side + i;
                    indices.Add(new int3(a, a + 1, a + side));
                    indices.Add(new int3(a + 1, a + side + 1, a + side));
                }
            indices.Add(new int3(0, 0, 1)); // degenerate: matches nothing
            int3[] input = indices.ToArray();
            var expanded = new Triangle[input.Length];
            var ops = new IndexedTriangleOps { Vertices = vertices };
            for (int k = 0; k < input.Length; k++) expanded[k] = ops.Get(input[k]);
            try
            {
                // Act and assert
                RunFlat<int3, IndexedTriangleOps, Triangle, TriangleOps>(input, ops, expanded, Seed + 13, containsPoints: false, pairs: false);
            }
            finally
            {
                vertices.Dispose();
            }
        }

        [Test]
        public void FlatBvhUpdateJob_OverCapsules_MatchesManagedRefitOrRebuild()
        {
            // Arrange
            var rng = new Random(Seed + 4);
            Capsule[] input = RandomCapsules(rng, withInfinite: false);
            var velocity = new double3[input.Length];
            for (int i = 0; i < velocity.Length; i++) velocity[i] = RandomPoint(rng, 2_000);
            const double threshold = 1.2;
            var managed = new FlatPrimitiveBvh<Capsule, CapsuleOps> { LeafSize = 2 };
            managed.Build(input);
            var tree = new NativeFlatPrimitiveBvh<Capsule, ProbedOps<Capsule, CapsuleOps>>(N, Allocator.TempJob, leafSize: 2);
            int managedRebuilds = 0;
            var nInput = new NativeArray<Capsule>(input, Allocator.TempJob);
            try
            {
                new FlatBvhBuildJob<Capsule, ProbedOps<Capsule, CapsuleOps>> { Tree = tree, Input = nInput }.Schedule().Complete();

                for (int frame = 0; frame < 40; frame++)
                {
                    // Act: move every capsule, then refit or rebuild in both; frame 20 drops elements, which forces a rebuild
                    if (frame == 20)
                    {
                        Array.Resize(ref input, input.Length - 100);
                        nInput.Dispose();
                        nInput = new NativeArray<Capsule>(input, Allocator.TempJob);
                        managed.Build(input);
                        managedRebuilds++;
                    }
                    else
                    {
                        for (int i = 0; i < input.Length; i++)
                        {
                            double3 v = velocity[i];
                            input[i].AX += v.x; input[i].AY += v.y; input[i].AZ += v.z;
                            input[i].BX += v.x; input[i].BY += v.y; input[i].BZ -= v.z;
                            managed.Set(i, input[i]);
                        }
                        nInput.CopyFrom(input);
                        if (managed.RefitOrRebuild(threshold)) managedRebuilds++;
                    }
                    new FlatBvhUpdateJob<Capsule, ProbedOps<Capsule, CapsuleOps>> { Tree = tree, Input = nInput, RebuildThreshold = threshold }.Schedule().Complete();

                    // Assert
                    Assert.That(tree.Rebuilds, Is.EqualTo(managed.Rebuilds), $"rebuilds after frame {frame}");
                    AssertSameTree(tree, managed, comparePrimitives: true);
                    Assert.That(tree.Degradation.Equals(managed.Degradation), $"degradation after frame {frame}");
                    Assert.That(tree.SahCost.Equals(FlatBvh.SahCost(managed.Nodes)), $"SAH cost after frame {frame}");
                }
                Assert.That(managedRebuilds, Is.GreaterThan(1), "only the length change rebuilt; the threshold was never compared");
                Assert.That(managedRebuilds, Is.LessThan(40), "every frame rebuilt; refits were never compared");
                AssertNoManagedCalls();
            }
            finally
            {
                tree.Dispose(); nInput.Dispose();
            }
        }

        [Test]
        public void DynamicTreeJobs_OverAabbs_MatchDynamicPrimitiveTree() =>
            RunDynamic<Aabb, AabbOps>(RandomAabbs(new Random(Seed + 5)), Seed + 15, (p, d) =>
            {
                p.MinX += d.x; p.MaxX += d.x; p.MinY += d.y; p.MaxY += d.y; p.MinZ += d.z; p.MaxZ += d.z;
                return p;
            }, containsPoints: true);

        [Test]
        public void DynamicTreeJobs_OverObbs_MatchDynamicPrimitiveTree() =>
            RunDynamic<Obb, ObbOps>(RandomObbs(new Random(Seed + 32)), Seed + 33, (p, d) =>
            {
                p.X += d.x; p.Y += d.y; p.Z += d.z;
                return p;
            }, containsPoints: true);

        [Test]
        public void DynamicTreeJobs_OverCapsules_MatchDynamicPrimitiveTree() =>
            RunDynamic<Capsule, CapsuleOps>(RandomCapsules(new Random(Seed + 6), withInfinite: false), Seed + 16, (p, d) =>
            {
                p.AX += d.x; p.BX += d.x; p.AY += d.y; p.BY += d.y; p.AZ += d.z; p.BZ += d.z;
                return p;
            }, containsPoints: true);

        [Test]
        public void DynamicTreeJobs_OverTriangles_MatchDynamicPrimitiveTree() =>
            RunDynamic<Triangle, TriangleOps>(RandomTriangles(new Random(Seed + 7)), Seed + 17, (p, d) =>
            {
                p.AX += d.x; p.BX += d.x; p.CX += d.x; p.AY += d.y; p.BY += d.y; p.CY += d.y; p.AZ += d.z; p.BZ += d.z; p.CZ += d.z;
                return p;
            }, containsPoints: false, pairs: false);

        [Test]
        public void FlatMixedBvhJobs_MatchFlatMixedBvh()
        {
            // Arrange
            var scene = new MixedScene(new Random(Seed + 20), withInfinite: true);
            var queries = new Queries(new Random(Seed + 21));
            var managed = new FlatMixedBvh();
            managed.Build(scene.Spheres, scene.Boxes, scene.Capsules, scene.Triangles, scene.Obbs);
            var tree = new NativeFlatMixedBvh(16, Allocator.TempJob);
            var input = new NativeMixedScene(scene);
            var results = new QueryOutputs(queries);
            var more = new NearestAndPairs(queries);
            try
            {
                // Act: one build that grows the lists, then seven query jobs that read the tree at the same time
                JobHandle build = new FlatMixedBvhBuildJob
                {
                    Tree = tree, Spheres = input.Spheres, Boxes = input.Boxes, Capsules = input.Capsules, Triangles = input.Triangles, Obbs = input.Obbs
                }.Schedule();
                var handles = new NativeArray<JobHandle>(7, Allocator.Temp);
                handles[0] = new FlatMixedBvhQuerySpheresJob { Tree = tree, Queries = results.Spheres, Hits = results.SphereHits.AsWriter() }.Schedule(QueryCount, 16, build);
                handles[1] = new FlatMixedBvhQueryPointsJob { Tree = tree, Points = results.Points, Hits = results.PointHits.AsWriter() }.Schedule(QueryCount, 16, build);
                handles[2] = new FlatMixedBvhRayCastJob { Tree = tree, Rays = results.Rays, Results = results.RayHits }.Schedule(QueryCount, 16, build);
                handles[3] = new FlatMixedBvhRayCastAnyJob { Tree = tree, Rays = results.Rays, Results = results.RayAnyHits }.Schedule(QueryCount, 16, build);
                handles[4] = new FlatMixedBvhNearestJob { Tree = tree, Points = results.Points, Results = more.Nearest }.Schedule(QueryCount, 16, build);
                handles[5] = new FlatMixedBvhNearestKJob { Tree = tree, Queries = more.Queries, K = KNearest, Results = more.NearestK }.Schedule(QueryCount, 16, build);
                handles[6] = new FlatMixedBvhPairsJob { Tree = tree, Pairs = more.Pairs }.Schedule(build);
                JobHandle.CombineDependencies(handles).Complete();
                handles.Dispose();

                // Assert
                AssertSameTree(tree, managed);
                var expected = new FlatMixedQueries { Tree = managed };
                AssertSameResults(results, queries, expected, containsPoints: true);
                AssertSameNearestAndPairs(more, queries, expected);
            }
            finally
            {
                tree.Dispose(); input.Dispose(); results.Dispose(); more.Dispose();
            }
        }

        [Test]
        public void FlatMixedBvhUpdateJob_MatchesManagedUpdate()
        {
            // Arrange
            var rng = new Random(Seed + 22);
            var scene = new MixedScene(rng, withInfinite: false);
            const double threshold = 1.2;
            const int frames = 30;
            var managed = new FlatMixedBvh { LeafSize = 2 };
            var tree = new NativeFlatMixedBvh(16, Allocator.TempJob, leafSize: 2);
            int rebuilds = 0;
            try
            {
                for (int frame = 0; frame < frames; frame++)
                {
                    // Act: frame 0 builds, frame 15 turns one sphere into a box, and the others move every primitive
                    if (frame == 15)
                    {
                        Sphere4 last = scene.Spheres[^1];
                        Array.Resize(ref scene.Spheres, scene.Spheres.Length - 1);
                        Array.Resize(ref scene.Boxes, scene.Boxes.Length + 1);
                        scene.Boxes[^1] = new Aabb(last.X - 100, last.Y - 100, last.Z - 100, last.X + 100, last.Y + 100, last.Z + 100);
                    }
                    else if (frame > 0) scene.Move(rng, 4_000);
                    bool rebuilt = managed.Update(scene.Spheres, scene.Boxes, scene.Capsules, scene.Triangles, scene.Obbs, threshold);
                    if (rebuilt) rebuilds++;
                    using (var input = new NativeMixedScene(scene))
                        new FlatMixedBvhUpdateJob
                        {
                            Tree = tree, Spheres = input.Spheres, Boxes = input.Boxes, Capsules = input.Capsules, Triangles = input.Triangles, Obbs = input.Obbs,
                            RebuildThreshold = threshold
                        }.Schedule().Complete();

                    // Assert
                    Assert.That(rebuilt || (frame != 0 && frame != 15), $"frame {frame} changed the counts without a rebuild");
                    Assert.That(tree.Rebuilds, Is.EqualTo(managed.Rebuilds), $"rebuilds after frame {frame}");
                    AssertSameTree(tree, managed);
                    Assert.That(tree.Degradation.Equals(managed.Degradation), $"degradation after frame {frame}");
                }
                Assert.That(rebuilds, Is.GreaterThan(2), "only changed counts rebuilt; the threshold was never compared");
                Assert.That(rebuilds, Is.LessThan(frames), "every frame rebuilt; refits were never compared");
            }
            finally
            {
                tree.Dispose();
            }
        }

        [Test]
        public void DynamicMixedTreeJobs_MatchDynamicMixedTree()
        {
            // Arrange: the same number of each type, so that proxies of every type are created, moved, retyped and destroyed
            var scene = new MixedScene(new Random(Seed + 23), withInfinite: false);
            var moved = new MixedScene(new Random(Seed + 23), withInfinite: false);
            moved.Move(new Random(Seed + 24), 3_000);
            int perType = scene.Spheres.Length;
            var queries = new Queries(new Random(Seed + 25));
            const double marginAbsolute = 2_000, marginRelative = 0.25;

            var managed = new DynamicMixedTree(4, marginAbsolute, marginRelative);
            var managedIds = new int[5 * perType];
            for (int i = 0; i < perType; i++)
            {
                managedIds[5 * i] = managed.CreateProxy(scene.Spheres[i], 5 * i);
                managedIds[5 * i + 1] = managed.CreateProxy(scene.Boxes[i], 5 * i + 1);
                managedIds[5 * i + 2] = managed.CreateProxy(scene.Capsules[i], 5 * i + 2);
                managedIds[5 * i + 3] = managed.CreateProxy(scene.Triangles[i], 5 * i + 3);
                managedIds[5 * i + 4] = managed.CreateProxy(scene.Obbs[i], 5 * i + 4);
            }
            for (int i = 0; i < perType; i++)
            {
                int shift = MixedMoveJob.ShiftOf(i);
                managed.MoveProxy(managedIds[5 * i + shift], moved.Spheres[i]);
                managed.MoveProxy(managedIds[5 * i + (1 + shift) % 5], moved.Boxes[i]);
                managed.MoveProxy(managedIds[5 * i + (2 + shift) % 5], moved.Capsules[i]);
                managed.MoveProxy(managedIds[5 * i + (3 + shift) % 5], moved.Triangles[i]);
                managed.MoveProxy(managedIds[5 * i + (4 + shift) % 5], moved.Obbs[i]);
            }
            int destroyed = perType;
            for (int i = 0; i < destroyed; i++) managed.DestroyProxy(managedIds[i]);

            var tree = new NativeDynamicMixedTree(4, Allocator.TempJob, marginAbsolute, marginRelative);
            var input = new NativeMixedScene(scene);
            var moves = new NativeMixedScene(moved);
            var ids = new NativeArray<int>(managedIds.Length, Allocator.TempJob);
            var results = new QueryOutputs(queries);
            var more = new NearestAndPairs(queries);
            try
            {
                // Act: create, move and destroy, then seven query jobs that read the tree at the same time
                JobHandle h = new MixedCreateJob
                {
                    Tree = tree, Spheres = input.Spheres, Boxes = input.Boxes, Capsules = input.Capsules, Triangles = input.Triangles, Obbs = input.Obbs, Ids = ids
                }.Schedule();
                h = new MixedMoveJob
                {
                    Tree = tree, Spheres = moves.Spheres, Boxes = moves.Boxes, Capsules = moves.Capsules, Triangles = moves.Triangles, Obbs = moves.Obbs, Ids = ids
                }.Schedule(h);
                h = new DynamicMixedTreeDestroyJob { Tree = tree, Ids = ids.GetSubArray(0, destroyed) }.Schedule(h);
                var handles = new NativeArray<JobHandle>(7, Allocator.Temp);
                handles[0] = new DynamicMixedTreeQuerySpheresJob { Tree = tree, Queries = results.Spheres, Hits = results.SphereHits.AsWriter() }.Schedule(QueryCount, 16, h);
                handles[1] = new DynamicMixedTreeQueryPointsJob { Tree = tree, Points = results.Points, Hits = results.PointHits.AsWriter() }.Schedule(QueryCount, 16, h);
                handles[2] = new DynamicMixedTreeRayCastJob { Tree = tree, Rays = results.Rays, Results = results.RayHits }.Schedule(QueryCount, 16, h);
                handles[3] = new DynamicMixedTreeRayCastAnyJob { Tree = tree, Rays = results.Rays, Results = results.RayAnyHits }.Schedule(QueryCount, 16, h);
                handles[4] = new DynamicMixedTreeNearestJob { Tree = tree, Points = results.Points, Results = more.Nearest }.Schedule(QueryCount, 16, h);
                handles[5] = new DynamicMixedTreeNearestKJob { Tree = tree, Queries = more.Queries, K = KNearest, Results = more.NearestK }.Schedule(QueryCount, 16, h);
                handles[6] = new DynamicMixedTreePairsJob { Tree = tree, Pairs = more.Pairs }.Schedule(h);
                JobHandle.CombineDependencies(handles).Complete();
                handles.Dispose();

                // Assert
                for (int i = 0; i < ids.Length; i++) Assert.That(ids[i], Is.EqualTo(managedIds[i]), $"id of proxy {i}");
                Assert.That(tree.Reinserts, Is.EqualTo(managed.Reinserts));
                Assert.That(managed.Reinserts, Is.GreaterThan(0).And.LessThan(ids.Length), "every move or no move reinserted");
                Assert.That(tree.Validate(), Is.EqualTo(ids.Length - destroyed));
                Assert.That(tree.Height, Is.EqualTo(managed.Height));
                for (int type = 0; type < 5; type++)
                {
                    Assert.That(tree.CountOf((PrimitiveType)type), Is.EqualTo(managed.CountOf((PrimitiveType)type)), $"count of {(PrimitiveType)type}");
                    Assert.That(tree.CountOf((PrimitiveType)type), Is.GreaterThan(0));
                }
                for (int i = destroyed; i < ids.Length; i++)
                {
                    Assert.That(tree.TypeOf(ids[i]), Is.EqualTo(managed.TypeOf(ids[i])), $"type of proxy {i}");
                    Assert.That(tree.GetUserData(ids[i]), Is.EqualTo(i), $"user data of proxy {i}");
                }
                var expected = new DynamicMixedQueries { Tree = managed };
                AssertSameResults(results, queries, expected, containsPoints: true);
                AssertSameNearestAndPairs(more, queries, expected);
            }
            finally
            {
                tree.Dispose(); input.Dispose(); moves.Dispose(); ids.Dispose(); results.Dispose(); more.Dispose();
            }
        }

        [Test]
        public void DynamicSphereTreeEditJobs_MatchDynamicSphereTree()
        {
            // Arrange: finite spheres, because an infinite one is the closest hit of every ray
            var rng = new Random(Seed + 8);
            int extra = N / 3;
            var spheres = new Sphere4[N + extra];
            for (int i = 0; i < spheres.Length; i++)
            {
                double3 c = RandomPoint(rng, Extent);
                spheres[i] = new Sphere4(c.x, c.y, c.z, (i % 97 == 0 ? -1 : 1) * (10 + rng.NextDouble() * 4_000));
            }
            var moves = new Sphere4[N];
            for (int i = 0; i < N; i++)
            {
                moves[i] = spheres[i];
                if (i % 2 == 0) continue;
                double3 d = RandomPoint(rng, i % 3 == 0 ? 20_000 : 5);
                moves[i].X += d.x; moves[i].Y += d.y; moves[i].Z += d.z;
            }
            var queries = new Queries(new Random(Seed + 18));
            const double marginAbsolute = 10, marginRelative = 0.25;

            var managed = new DynamicSphereTree(4, marginAbsolute, marginRelative);
            var managedIds = new int[N + extra];
            for (int i = 0; i < N; i++) managedIds[i] = managed.CreateProxy(spheres[i], 1000 + i);
            for (int i = 0; i < N; i++) managed.MoveProxy(managedIds[i], moves[i]);
            for (int i = 0; i < N / 5; i++) managed.DestroyProxy(managedIds[i]);
            for (int i = N; i < N + extra; i++) managedIds[i] = managed.CreateProxy(spheres[i], 1000 + i);

            var tree = new NativeDynamicSphereTree(4, Allocator.TempJob, marginAbsolute, marginRelative);
            var first = new NativeArray<Sphere4>(spheres.AsSpan(0, N).ToArray(), Allocator.TempJob);
            var second = new NativeArray<Sphere4>(spheres.AsSpan(N).ToArray(), Allocator.TempJob);
            var nMoves = new NativeArray<Sphere4>(moves, Allocator.TempJob);
            var userData = new NativeArray<int>(N + extra, Allocator.TempJob);
            for (int i = 0; i < userData.Length; i++) userData[i] = 1000 + i;
            var ids = new NativeArray<int>(N + extra, Allocator.TempJob);
            var results = new QueryOutputs(queries);
            try
            {
                // Act: create, move, destroy the first fifth, create more (reusing freed nodes), then query at the same time
                JobHandle h = new DynamicSphereTreeCreateJob { Tree = tree, Primitives = first, UserData = userData.GetSubArray(0, N), Ids = ids.GetSubArray(0, N) }.Schedule();
                h = new DynamicSphereTreeMoveJob { Tree = tree, Ids = ids.GetSubArray(0, N), Primitives = nMoves }.Schedule(h);
                h = new DynamicSphereTreeDestroyJob { Tree = tree, Ids = ids.GetSubArray(0, N / 5) }.Schedule(h);
                h = new DynamicSphereTreeCreateJob { Tree = tree, Primitives = second, UserData = userData.GetSubArray(N, extra), Ids = ids.GetSubArray(N, extra) }.Schedule(h);
                JobHandle any = new DynamicSphereTreeRayCastAnyJob { Tree = tree, Rays = results.Rays, Results = results.RayAnyHits }.Schedule(QueryCount, 16, h);
                JobHandle.CombineDependencies(
                    new DynamicSphereTreeQuerySpheresJob { Tree = tree, Queries = results.Spheres, Hits = results.SphereHits.AsWriter() }.Schedule(QueryCount, 16, h),
                    new DynamicSphereTreeQueryPointsJob { Tree = tree, Points = results.Points, Hits = results.PointHits.AsWriter() }.Schedule(QueryCount, 16, h),
                    new DynamicSphereTreeRayCastJob { Tree = tree, Rays = results.Rays, Results = results.RayHits }.Schedule(QueryCount, 16, h)).Complete();
                any.Complete();

                // Assert
                for (int i = 0; i < N + extra; i++) Assert.That(ids[i], Is.EqualTo(managedIds[i]), $"id of proxy {i}");
                AssertReusedIds(ids, N);
                Assert.That(tree.Reinserts, Is.EqualTo(managed.Reinserts));
                Assert.That(managed.Reinserts, Is.GreaterThan(0), "no move reinserted; the comparison proves nothing");
                Assert.That(tree.Validate(), Is.EqualTo(managed.Validate()));
                Assert.That(tree.Validate(), Is.EqualTo(N - N / 5 + extra));
                Assert.That(tree.ProxyCount, Is.EqualTo(managed.ProxyCount));
                Assert.That(tree.NodeCount, Is.EqualTo(managed.NodeCount));
                Assert.That(tree.Height, Is.EqualTo(managed.Height));
                var live = new HashSet<int>();
                for (int i = N / 5; i < N + extra; i++)
                {
                    live.Add(ids[i]);
                    Assert.That(tree.IsProxy(ids[i]), $"proxy {i} is not live");
                    Assert.That(tree.GetUserData(ids[i]), Is.EqualTo(1000 + i), $"user data of proxy {i}");
                }
                for (int i = 0; i < N / 5; i++)
                    if (!live.Contains(ids[i])) Assert.That(tree.IsProxy(ids[i]), Is.False, $"destroyed proxy {i} is still live");
                AssertSameResults(results, queries, new DynamicSphereQueries { Tree = managed }, containsPoints: true);
            }
            finally
            {
                tree.Dispose(); first.Dispose(); second.Dispose(); nMoves.Dispose(); userData.Dispose(); ids.Dispose(); results.Dispose();
            }
        }

        /// <summary>
        /// Builds a native tree over <paramref name="input"/> with <paramref name="ops"/> in a Burst job, runs every query
        /// job at the same time, and compares the tree and results with a managed tree over <paramref name="managedInput"/>,
        /// whose elements must be the same shapes.
        /// </summary>
        private static void RunFlat<T, TOps, TM, TMOps>(T[] input, TOps ops, TM[] managedInput, int querySeed, bool containsPoints, bool pairs)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
            where TM : unmanaged where TMOps : struct, IPrimitiveOps<TM>
        {
            // Arrange
            var queries = new Queries(new Random(querySeed));
            var managed = new FlatPrimitiveBvh<TM, TMOps>();
            managed.Build(managedInput);
            var tree = new NativeFlatPrimitiveBvh<T, ProbedOps<T, TOps>>(16, Allocator.TempJob, ops: new ProbedOps<T, TOps> { Inner = ops });
            var nInput = new NativeArray<T>(input, Allocator.TempJob);
            var results = new QueryOutputs(queries);
            var nearest = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
            var nNearestQueries = new NativeArray<Sphere4>(NativeBvhTests.NearestKQueries(queries.Spheres), Allocator.TempJob);
            var nearestK = new NativeArray<BvhHit>(QueryCount * KNearest, Allocator.TempJob);
            var nPairs = new NativeList<int2>(1024, Allocator.TempJob);
            try
            {
                // Act: one build that grows the lists, then seven query jobs that read the tree at the same time
                JobHandle build = new FlatBvhBuildJob<T, ProbedOps<T, TOps>> { Tree = tree, Input = nInput }.Schedule();
                var handles = new NativeArray<JobHandle>(7, Allocator.Temp);
                handles[0] = new FlatBvhQuerySpheresJob<T, ProbedOps<T, TOps>> { Tree = tree, Queries = results.Spheres, Hits = results.SphereHits.AsWriter() }.Schedule(QueryCount, 16, build);
                handles[1] = new FlatBvhQueryPointsJob<T, ProbedOps<T, TOps>> { Tree = tree, Points = results.Points, Hits = results.PointHits.AsWriter() }.Schedule(QueryCount, 16, build);
                handles[2] = new FlatBvhRayCastJob<T, ProbedOps<T, TOps>> { Tree = tree, Rays = results.Rays, Results = results.RayHits }.Schedule(QueryCount, 16, build);
                handles[3] = new FlatBvhNearestJob<T, ProbedOps<T, TOps>> { Tree = tree, Points = results.Points, Results = nearest }.Schedule(QueryCount, 16, build);
                handles[4] = new FlatBvhPairsJob<T, ProbedOps<T, TOps>> { Tree = tree, Pairs = nPairs }.Schedule(build);
                handles[5] = new FlatBvhRayCastAnyJob<T, ProbedOps<T, TOps>> { Tree = tree, Rays = results.Rays, Results = results.RayAnyHits }.Schedule(QueryCount, 16, build);
                handles[6] = new FlatBvhNearestKJob<T, ProbedOps<T, TOps>> { Tree = tree, Queries = nNearestQueries, K = KNearest, Results = nearestK }.Schedule(QueryCount, 16, build);
                JobHandle.CombineDependencies(handles).Complete();
                handles.Dispose();
                AssertNoManagedCalls();

                // Assert: the same tree
                AssertSameTree(tree, managed, comparePrimitives: typeof(T) == typeof(TM));
                Assert.That(tree.SahCost.Equals(FlatBvh.SahCost(managed.Nodes)), "SAH cost");

                // Assert: every query gives the same answer
                long sphereTotal = 0, pointTotal = 0, rayTotal = 0, nearestKTotal = 0;
                var expectedK = new BvhHit[KNearest];
                NativeStream.Reader sphereReader = results.SphereHits.AsReader(), pointReader = results.PointHits.AsReader();
                for (int q = 0; q < QueryCount; q++)
                {
                    Sphere4 s = queries.Spheres[q];
                    var expected = new ListVisitor { Hits = new List<int>() };
                    managed.QuerySphere(s.X, s.Y, s.Z, s.R, ref expected);
                    List<int> actual = ReadInts(ref sphereReader, q);
                    CollectionAssert.AreEquivalent(expected.Hits, actual, $"sphere query {q}");
                    sphereTotal += actual.Count;

                    double3 p = queries.Points[q];
                    expected = new ListVisitor { Hits = new List<int>() };
                    managed.QueryPoint(p.x, p.y, p.z, ref expected);
                    actual = ReadInts(ref pointReader, q);
                    CollectionAssert.AreEquivalent(expected.Hits, actual, $"point query {q}");
                    pointTotal += actual.Count;

                    BvhRay r = queries.Rays[q];
                    int hit = managed.RayCastClosest(r.ToRayQuery(), r.MaxDistance, out double t);
                    Assert.That(results.RayHits[q].Index, Is.EqualTo(hit), $"ray {q}");
                    Assert.That(results.RayHits[q].Distance.Equals(t), $"ray {q} distance {results.RayHits[q].Distance} != {t}");
                    Assert.That(results.RayAnyHits[q], Is.EqualTo(hit >= 0), $"any-hit ray {q}");
                    if (hit >= 0) rayTotal++;

                    hit = managed.Nearest(p.x, p.y, p.z, out double d);
                    Assert.That(nearest[q].Index, Is.EqualTo(hit), $"nearest {q}");
                    Assert.That(nearest[q].Distance.Equals(d), $"nearest {q} distance {nearest[q].Distance} != {d}");

                    Sphere4 kq = nNearestQueries[q];
                    int found = managed.NearestK(kq.X, kq.Y, kq.Z, expectedK, kq.R);
                    nearestKTotal += NativeBvhTests.AssertSameNearestK(nearestK, q, KNearest, expectedK, found);
                }
                Assert.That(nearestKTotal, Is.GreaterThan(QueryCount), "k-nearest queries found too few finite distances; the comparison proves nothing");
                var expectedPairs = new PairSetVisitor { Pairs = new HashSet<(int, int)>() };
                managed.ForEachOverlappingPair(ref expectedPairs);
                var actualPairs = new HashSet<(int, int)>();
                for (int k = 0; k < nPairs.Length; k++)
                    Assert.That(actualPairs.Add(Ordered(nPairs[k].x, nPairs[k].y)), $"pair {nPairs[k]} reported twice");
                Assert.That(actualPairs.SetEquals(expectedPairs.Pairs), "overlapping pairs differ");

                Assert.That(sphereTotal, Is.GreaterThan(0), "no sphere query hit; the comparison proves nothing");
                Assert.That(rayTotal, Is.GreaterThan(0), "no ray hit; the comparison proves nothing");
                if (containsPoints) Assert.That(pointTotal, Is.GreaterThan(0), "no point query hit; the comparison proves nothing");
                if (pairs) Assert.That(actualPairs.Count, Is.GreaterThan(0), "no overlapping pair; the comparison proves nothing");
            }
            finally
            {
                tree.Dispose(); nInput.Dispose(); results.Dispose(); nearest.Dispose(); nPairs.Dispose();
                nNearestQueries.Dispose(); nearestK.Dispose();
            }
        }

        /// <summary>
        /// Creates the first N primitives, moves all of them (odd ones by <paramref name="move"/>), destroys the first
        /// fifth and creates the rest, which reuses freed nodes, in Burst jobs and in a managed tree; then compares ids,
        /// structure and the results of seven query jobs that run at the same time.
        /// </summary>
        private static void RunDynamic<T, TOps>(T[] prims, int querySeed, Func<T, double3, T> move, bool containsPoints, bool pairs = true)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            // Arrange
            var rng = new Random(querySeed);
            int extra = prims.Length - N;
            Assert.That(extra, Is.GreaterThan(0));
            var moves = new T[N];
            for (int i = 0; i < N; i++) moves[i] = i % 2 == 0 ? prims[i] : move(prims[i], RandomPoint(rng, i % 3 == 0 ? 20_000 : 5));
            var queries = new Queries(rng);
            const double marginAbsolute = 10, marginRelative = 0.25;

            var managed = new DynamicPrimitiveTree<T, TOps>(4, marginAbsolute, marginRelative);
            var managedIds = new int[prims.Length];
            for (int i = 0; i < N; i++) managedIds[i] = managed.CreateProxy(prims[i], i);
            for (int i = 0; i < N; i++) managed.MoveProxy(managedIds[i], moves[i]);
            for (int i = 0; i < N / 5; i++) managed.DestroyProxy(managedIds[i]);
            for (int i = N; i < prims.Length; i++) managedIds[i] = managed.CreateProxy(prims[i], i);

            var tree = new NativeDynamicPrimitiveTree<T, ProbedOps<T, TOps>>(4, Allocator.TempJob, marginAbsolute, marginRelative);
            var first = new NativeArray<T>(prims.AsSpan(0, N).ToArray(), Allocator.TempJob);
            var second = new NativeArray<T>(prims.AsSpan(N).ToArray(), Allocator.TempJob);
            var nMoves = new NativeArray<T>(moves, Allocator.TempJob);
            var userData = new NativeArray<int>(prims.Length, Allocator.TempJob);
            for (int i = 0; i < userData.Length; i++) userData[i] = i;
            var ids = new NativeArray<int>(prims.Length, Allocator.TempJob);
            var results = new QueryOutputs(queries);
            var nearest = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
            var nNearestQueries = new NativeArray<Sphere4>(NativeBvhTests.NearestKQueries(queries.Spheres), Allocator.TempJob);
            var nearestK = new NativeArray<BvhHit>(QueryCount * KNearest, Allocator.TempJob);
            var nPairs = new NativeList<int2>(1024, Allocator.TempJob);
            try
            {
                // Act
                JobHandle h = new DynamicTreeCreateJob<T, ProbedOps<T, TOps>> { Tree = tree, Primitives = first, UserData = userData.GetSubArray(0, N), Ids = ids.GetSubArray(0, N) }.Schedule();
                h = new DynamicTreeMoveJob<T, ProbedOps<T, TOps>> { Tree = tree, Ids = ids.GetSubArray(0, N), Primitives = nMoves }.Schedule(h);
                h = new DynamicTreeDestroyJob<T, ProbedOps<T, TOps>> { Tree = tree, Ids = ids.GetSubArray(0, N / 5) }.Schedule(h);
                h = new DynamicTreeCreateJob<T, ProbedOps<T, TOps>> { Tree = tree, Primitives = second, UserData = userData.GetSubArray(N, extra), Ids = ids.GetSubArray(N, extra) }.Schedule(h);
                JobHandle any = new DynamicTreeRayCastAnyJob<T, ProbedOps<T, TOps>> { Tree = tree, Rays = results.Rays, Results = results.RayAnyHits }.Schedule(QueryCount, 16, h);
                JobHandle near = JobHandle.CombineDependencies(
                    new DynamicTreeNearestJob<T, ProbedOps<T, TOps>> { Tree = tree, Points = results.Points, Results = nearest }.Schedule(QueryCount, 16, h),
                    new DynamicTreeNearestKJob<T, ProbedOps<T, TOps>> { Tree = tree, Queries = nNearestQueries, K = KNearest, Results = nearestK }.Schedule(QueryCount, 16, h),
                    new DynamicTreePairsJob<T, ProbedOps<T, TOps>> { Tree = tree, Pairs = nPairs }.Schedule(h));
                JobHandle.CombineDependencies(
                    new DynamicTreeQuerySpheresJob<T, ProbedOps<T, TOps>> { Tree = tree, Queries = results.Spheres, Hits = results.SphereHits.AsWriter() }.Schedule(QueryCount, 16, h),
                    new DynamicTreeQueryPointsJob<T, ProbedOps<T, TOps>> { Tree = tree, Points = results.Points, Hits = results.PointHits.AsWriter() }.Schedule(QueryCount, 16, h),
                    new DynamicTreeRayCastJob<T, ProbedOps<T, TOps>> { Tree = tree, Rays = results.Rays, Results = results.RayHits }.Schedule(QueryCount, 16, h)).Complete();
                any.Complete();
                near.Complete();
                AssertNoManagedCalls();

                // Assert
                for (int i = 0; i < prims.Length; i++) Assert.That(ids[i], Is.EqualTo(managedIds[i]), $"id of proxy {i}");
                AssertReusedIds(ids, N);
                Assert.That(tree.Reinserts, Is.EqualTo(managed.Reinserts));
                Assert.That(managed.Reinserts, Is.GreaterThan(0), "no move reinserted; the comparison proves nothing");
                Assert.That(tree.Validate(), Is.EqualTo(managed.Validate()));
                Assert.That(tree.Validate(), Is.EqualTo(prims.Length - N / 5));
                Assert.That(tree.ProxyCount, Is.EqualTo(managed.ProxyCount));
                Assert.That(tree.NodeCount, Is.EqualTo(managed.NodeCount));
                Assert.That(tree.Height, Is.EqualTo(managed.Height));
                AssertSameResults(results, queries, new DynamicPrimitiveQueries<T, TOps> { Tree = managed }, containsPoints);

                // Assert: nearest, k-nearest and pairs give the same answer
                long nearestKTotal = 0;
                var expectedK = new BvhHit[KNearest];
                for (int q = 0; q < QueryCount; q++)
                {
                    double3 p = queries.Points[q];
                    int hit = managed.Nearest(p.x, p.y, p.z, out double d);
                    Assert.That(nearest[q].Index, Is.EqualTo(hit), $"nearest {q}");
                    Assert.That(nearest[q].Distance.Equals(d), $"nearest {q} distance {nearest[q].Distance} != {d}");

                    Sphere4 kq = nNearestQueries[q];
                    int found = managed.NearestK(kq.X, kq.Y, kq.Z, expectedK, kq.R);
                    nearestKTotal += NativeBvhTests.AssertSameNearestK(nearestK, q, KNearest, expectedK, found);
                }
                Assert.That(nearestKTotal, Is.GreaterThan(QueryCount), "k-nearest queries found too few finite distances; the comparison proves nothing");
                var expectedPairs = new PairSetVisitor { Pairs = new HashSet<(int, int)>() };
                managed.ForEachOverlappingPair(ref expectedPairs);
                var actualPairs = new HashSet<(int, int)>();
                for (int k = 0; k < nPairs.Length; k++)
                    Assert.That(actualPairs.Add(Ordered(nPairs[k].x, nPairs[k].y)), $"pair {nPairs[k]} reported twice");
                Assert.That(actualPairs.SetEquals(expectedPairs.Pairs), "overlapping pairs differ");
                if (pairs) Assert.That(actualPairs.Count, Is.GreaterThan(0), "no overlapping pair; the comparison proves nothing");
            }
            finally
            {
                tree.Dispose(); first.Dispose(); second.Dispose(); nMoves.Dispose(); userData.Dispose(); ids.Dispose(); results.Dispose();
                nearest.Dispose(); nNearestQueries.Dispose(); nearestK.Dispose(); nPairs.Dispose();
            }
        }

        private static void AssertSameResults<TQ>(QueryOutputs results, Queries queries, TQ managed, bool containsPoints) where TQ : IManagedQueries
        {
            long sphereTotal = 0, pointTotal = 0, rayTotal = 0;
            NativeStream.Reader sphereReader = results.SphereHits.AsReader(), pointReader = results.PointHits.AsReader();
            for (int q = 0; q < QueryCount; q++)
            {
                Sphere4 s = queries.Spheres[q];
                List<int> actual = ReadInts(ref sphereReader, q);
                CollectionAssert.AreEquivalent(managed.QuerySphere(s), actual, $"sphere query {q}");
                sphereTotal += actual.Count;

                actual = ReadInts(ref pointReader, q);
                CollectionAssert.AreEquivalent(managed.QueryPoint(queries.Points[q]), actual, $"point query {q}");
                pointTotal += actual.Count;

                int hit = managed.RayCast(queries.Rays[q], out double t);
                Assert.That(results.RayHits[q].Index, Is.EqualTo(hit), $"ray {q}");
                Assert.That(results.RayHits[q].Distance.Equals(t), $"ray {q} distance {results.RayHits[q].Distance} != {t}");
                Assert.That(results.RayAnyHits[q], Is.EqualTo(hit >= 0), $"any-hit ray {q}");
                if (hit >= 0) rayTotal++;
            }
            Assert.That(sphereTotal, Is.GreaterThan(0), "no sphere query hit; the comparison proves nothing");
            Assert.That(rayTotal, Is.GreaterThan(0), "no ray hit; the comparison proves nothing");
            if (containsPoints) Assert.That(pointTotal, Is.GreaterThan(0), "no point query hit; the comparison proves nothing");
        }

        private static void AssertSameTree<T, TOps, TM, TMOps>(in NativeFlatPrimitiveBvh<T, TOps> tree, FlatPrimitiveBvh<TM, TMOps> managed, bool comparePrimitives)
            where T : unmanaged where TOps : struct, IPrimitiveOps<T>
            where TM : unmanaged where TMOps : struct, IPrimitiveOps<TM>
        {
            Assert.That(tree.Count, Is.EqualTo(managed.Count));
            Assert.That(tree.NodeCount, Is.EqualTo(managed.NodeCount));
            NativeArray<FlatBvhNode>.ReadOnly nodes = tree.Nodes;
            for (int i = 0; i < nodes.Length; i++)
            {
                FlatBvhNode a = nodes[i], b = managed.Nodes[i];
                Assert.That(a.Start == b.Start && a.Count == b.Count && a.BuildArea.Equals(b.BuildArea) && SameBox(a.Box, b.Box), $"node {i} differs");
            }
            NativeArray<int>.ReadOnly leafToInput = tree.LeafToInput;
            NativeArray<T>.ReadOnly prims = tree.Primitives;
            for (int k = 0; k < leafToInput.Length; k++)
            {
                Assert.That(leafToInput[k], Is.EqualTo(managed.LeafToInput[k]), $"leafToInput[{k}]");
                if (comparePrimitives) Assert.That(prims[k].Equals(managed.Primitives[k]), $"primitive {k} differs");
            }
        }

        private static void AssertSameTree(in NativeFlatMixedBvh tree, FlatMixedBvh managed)
        {
            Assert.That(tree.Count, Is.EqualTo(managed.Count));
            Assert.That(tree.NodeCount, Is.EqualTo(managed.NodeCount));
            NativeArray<FlatBvhNode>.ReadOnly nodes = tree.Nodes;
            for (int i = 0; i < nodes.Length; i++)
            {
                FlatBvhNode a = nodes[i], b = managed.Nodes[i];
                Assert.That(a.Start == b.Start && a.Count == b.Count && a.BuildArea.Equals(b.BuildArea) && SameBox(a.Box, b.Box), $"node {i} differs");
            }
            NativeArray<int>.ReadOnly leafToInput = tree.LeafToInput;
            for (int k = 0; k < leafToInput.Length; k++) Assert.That(leafToInput[k], Is.EqualTo(managed.LeafToInput[k]), $"leafToInput[{k}]");
            for (int i = 0; i < managed.CountOf(PrimitiveType.Sphere); i++) Assert.That(tree.GetSphere(i).Equals(managed.GetSphere(i)), $"sphere {i} differs");
            for (int i = 0; i < managed.CountOf(PrimitiveType.Aabb); i++) Assert.That(tree.GetAabb(i).Equals(managed.GetAabb(i)), $"box {i} differs");
            for (int i = 0; i < managed.CountOf(PrimitiveType.Capsule); i++) Assert.That(tree.GetCapsule(i).Equals(managed.GetCapsule(i)), $"capsule {i} differs");
            for (int i = 0; i < managed.CountOf(PrimitiveType.Triangle); i++) Assert.That(tree.GetTriangle(i).Equals(managed.GetTriangle(i)), $"triangle {i} differs");
            for (int i = 0; i < managed.CountOf(PrimitiveType.Obb); i++) Assert.That(tree.GetObb(i).Equals(managed.GetObb(i)), $"oriented box {i} differs");
        }

        private static void AssertSameNearestAndPairs<TQ>(NearestAndPairs results, Queries queries, TQ managed) where TQ : IManagedMixedQueries
        {
            long nearestKTotal = 0;
            var expectedK = new BvhHit[KNearest];
            for (int q = 0; q < QueryCount; q++)
            {
                int hit = managed.Nearest(queries.Points[q], out double d);
                Assert.That(results.Nearest[q].Index, Is.EqualTo(hit), $"nearest {q}");
                Assert.That(results.Nearest[q].Distance.Equals(d), $"nearest {q} distance {results.Nearest[q].Distance} != {d}");
                int found = managed.NearestK(results.Queries[q], expectedK);
                nearestKTotal += NativeBvhTests.AssertSameNearestK(results.NearestK, q, KNearest, expectedK, found);
            }
            Assert.That(nearestKTotal, Is.GreaterThan(QueryCount), "k-nearest queries found too few finite distances; the comparison proves nothing");
            HashSet<(int, int)> expected = managed.Pairs(), actual = new HashSet<(int, int)>();
            for (int k = 0; k < results.Pairs.Length; k++)
                Assert.That(actual.Add(Ordered(results.Pairs[k].x, results.Pairs[k].y)), $"pair {results.Pairs[k]} reported twice");
            Assert.That(actual.SetEquals(expected), "overlapping pairs differ");
            Assert.That(actual.Count, Is.GreaterThan(0), "no overlapping pair; the comparison proves nothing");
        }

        /// <summary>Some proxy created after the destroys got the id of a destroyed one.</summary>
        private static void AssertReusedIds(NativeArray<int> ids, int firstBatch)
        {
            var destroyed = new HashSet<int>();
            for (int i = 0; i < firstBatch / 5; i++) destroyed.Add(ids[i]);
            bool reused = false;
            for (int i = firstBatch; i < ids.Length; i++) reused |= destroyed.Contains(ids[i]);
            Assert.That(reused, "the second batch reused no destroyed proxy's node");
        }

        private static void AssertNoManagedCalls() =>
            Assert.That(ManagedCallCounter.Count, Is.Zero, "geometry calls ran as managed code: a job was not compiled with Burst");

        private static Aabb[] RandomAabbs(Random rng)
        {
            var result = new Aabb[N + N / 3];
            for (int i = 0; i < result.Length; i++)
            {
                double3 c = RandomPoint(rng, Extent);
                double hx = 10 + rng.NextDouble() * 6_000, hy = 10 + rng.NextDouble() * 6_000, hz = 10 + rng.NextDouble() * 6_000;
                if (i % 89 == 0) hy = 0;                                 // flat: contains no point
                result[i] = new Aabb(c.x - hx, c.y - hy, c.z - hz, c.x + hx, c.y + hy, c.z + hz);
                if (i % 97 == 0) (result[i].MinX, result[i].MaxX) = (result[i].MaxX, result[i].MinX); // invalid
                if (i % 101 == 0) result[i].MaxZ = double.NaN;
            }
            return result;
        }

        private static Obb[] RandomObbs(Random rng)
        {
            var result = new Obb[N + N / 3];
            for (int i = 0; i < result.Length; i++)
            {
                double3 c = RandomPoint(rng, Extent);
                double hx = 10 + rng.NextDouble() * 6_000, hy = 10 + rng.NextDouble() * 6_000, hz = 10 + rng.NextDouble() * 6_000;
                if (i % 89 == 0) hy = 0;                                 // flat: contains no point
                result[i] = Obb.FromRotation(c.x, c.y, c.z, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, hx, hy, hz);
                if (i % 97 == 0) result[i].HU = -result[i].HU;           // invalid
                if (i % 101 == 0) result[i].VZ = double.NaN;
            }
            return result;
        }

        private static Capsule[] RandomCapsules(Random rng, bool withInfinite)
        {
            var result = new Capsule[N + N / 3];
            for (int i = 0; i < result.Length; i++)
            {
                double3 a = RandomPoint(rng, Extent), d = i % 89 == 0 ? default : RandomPoint(rng, 6_000); // A == B: a sphere
                result[i] = new Capsule(a.x, a.y, a.z, a.x + d.x, a.y + d.y, a.z + d.z, 10 + rng.NextDouble() * 4_000);
                if (i % 97 == 0) result[i].R = -result[i].R;
                if (i % 101 == 0) result[i].BY = double.NaN;
                if (withInfinite && i % 103 == 0) result[i].R = double.PositiveInfinity;
            }
            return result;
        }

        private static Triangle[] RandomTriangles(Random rng)
        {
            var result = new Triangle[N + N / 3];
            for (int i = 0; i < result.Length; i++)
            {
                double3 a = RandomPoint(rng, Extent), b = a + RandomPoint(rng, 8_000), c = a + RandomPoint(rng, 8_000);
                if (i % 97 == 0) c = a + (b - a) * 2;                     // collinear: invalid
                result[i] = new Triangle(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z);
                if (i % 101 == 0) result[i].CZ = double.NaN;
            }
            return result;
        }

        /// <summary>The same number of primitives of each type, with the special cases of their generators.</summary>
        private sealed class MixedScene
        {
            public Sphere4[] Spheres;
            public Aabb[] Boxes;
            public Capsule[] Capsules;
            public Triangle[] Triangles;
            public Obb[] Obbs;

            public MixedScene(Random rng, bool withInfinite)
            {
                const int perType = (N + N / 3) / 5;
                Capsule[] capsules = RandomCapsules(rng, withInfinite);
                Spheres = new Sphere4[perType];
                for (int i = 0; i < perType; i++) Spheres[i] = new Sphere4(capsules[^(i + 1)].AX, capsules[^(i + 1)].AY, capsules[^(i + 1)].AZ, capsules[^(i + 1)].R);
                Capsules = capsules.AsSpan(0, perType).ToArray();
                Boxes = RandomAabbs(rng).AsSpan(0, perType).ToArray();
                Triangles = RandomTriangles(rng).AsSpan(0, perType).ToArray();
                Obbs = RandomObbs(rng).AsSpan(0, perType).ToArray();
            }

            /// <summary>Moves every primitive by a random offset.</summary>
            public void Move(Random rng, double distance)
            {
                for (int i = 0; i < Spheres.Length; i++)
                {
                    double3 d = RandomPoint(rng, distance);
                    ref Sphere4 p = ref Spheres[i];
                    p.X += d.x; p.Y += d.y; p.Z += d.z;
                }
                for (int i = 0; i < Boxes.Length; i++)
                {
                    double3 d = RandomPoint(rng, distance);
                    ref Aabb p = ref Boxes[i];
                    p.MinX += d.x; p.MaxX += d.x; p.MinY += d.y; p.MaxY += d.y; p.MinZ += d.z; p.MaxZ += d.z;
                }
                for (int i = 0; i < Capsules.Length; i++)
                {
                    double3 d = RandomPoint(rng, distance);
                    ref Capsule p = ref Capsules[i];
                    p.AX += d.x; p.BX += d.x; p.AY += d.y; p.BY += d.y; p.AZ += d.z; p.BZ += d.z;
                }
                for (int i = 0; i < Triangles.Length; i++)
                {
                    double3 d = RandomPoint(rng, distance);
                    ref Triangle p = ref Triangles[i];
                    p.AX += d.x; p.BX += d.x; p.CX += d.x; p.AY += d.y; p.BY += d.y; p.CY += d.y; p.AZ += d.z; p.BZ += d.z; p.CZ += d.z;
                }
                for (int i = 0; i < Obbs.Length; i++)
                {
                    double3 d = RandomPoint(rng, distance);
                    ref Obb p = ref Obbs[i];
                    p.X += d.x; p.Y += d.y; p.Z += d.z;
                }
            }
        }

        private sealed class NativeMixedScene : IDisposable
        {
            public readonly NativeArray<Sphere4> Spheres;
            public readonly NativeArray<Aabb> Boxes;
            public readonly NativeArray<Capsule> Capsules;
            public readonly NativeArray<Triangle> Triangles;
            public readonly NativeArray<Obb> Obbs;

            public NativeMixedScene(MixedScene scene)
            {
                Spheres = new NativeArray<Sphere4>(scene.Spheres, Allocator.TempJob);
                Boxes = new NativeArray<Aabb>(scene.Boxes, Allocator.TempJob);
                Capsules = new NativeArray<Capsule>(scene.Capsules, Allocator.TempJob);
                Triangles = new NativeArray<Triangle>(scene.Triangles, Allocator.TempJob);
                Obbs = new NativeArray<Obb>(scene.Obbs, Allocator.TempJob);
            }

            public void Dispose()
            {
                Spheres.Dispose(); Boxes.Dispose(); Capsules.Dispose(); Triangles.Dispose(); Obbs.Dispose();
            }
        }

        /// <summary>The inputs and outputs of the nearest, k-nearest and pair jobs.</summary>
        private sealed class NearestAndPairs : IDisposable
        {
            public readonly NativeArray<Sphere4> Queries;
            public NativeArray<BvhHit> Nearest, NearestK;
            public NativeList<int2> Pairs;

            public NearestAndPairs(Queries queries)
            {
                Queries = new NativeArray<Sphere4>(NativeBvhTests.NearestKQueries(queries.Spheres), Allocator.TempJob);
                Nearest = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
                NearestK = new NativeArray<BvhHit>(QueryCount * KNearest, Allocator.TempJob);
                Pairs = new NativeList<int2>(1024, Allocator.TempJob);
            }

            public void Dispose()
            {
                Queries.Dispose(); Nearest.Dispose(); NearestK.Dispose(); Pairs.Dispose();
            }
        }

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

        private static (int, int) Ordered(int a, int b) => a < b ? (a, b) : (b, a);

        private static bool SameBox(in Box3 a, in Box3 b) =>
            a.MinX.Equals(b.MinX) && a.MinY.Equals(b.MinY) && a.MinZ.Equals(b.MinZ) &&
            a.MaxX.Equals(b.MaxX) && a.MaxY.Equals(b.MaxY) && a.MaxZ.Equals(b.MaxZ);

        /// <summary>Random query inputs; every tenth ray is parallel to an axis, so its inverse direction is infinite.</summary>
        private sealed class Queries
        {
            public readonly Sphere4[] Spheres = new Sphere4[QueryCount];
            public readonly double3[] Points = new double3[QueryCount];
            public readonly BvhRay[] Rays = new BvhRay[QueryCount];

            public Queries(Random rng)
            {
                for (int q = 0; q < QueryCount; q++)
                {
                    double3 c = RandomPoint(rng, Extent);
                    Spheres[q] = new Sphere4(c.x, c.y, c.z, 100 + rng.NextDouble() * 20_000);
                    Points[q] = RandomPoint(rng, Extent);
                    double3 dir = q % 10 == 0 ? new double3(0, q % 20 == 0 ? 1 : -1, 0) : math.normalize(RandomPoint(rng, 1));
                    Rays[q] = new BvhRay(RandomPoint(rng, Extent), dir, 1e6);
                }
                Spheres[0].R = 0;
                Spheres[1].Y = double.NaN;
            }
        }

        /// <summary>Native copies of the query inputs and the outputs of the query jobs.</summary>
        private sealed class QueryOutputs : IDisposable
        {
            public NativeArray<Sphere4> Spheres;
            public NativeArray<double3> Points;
            public NativeArray<BvhRay> Rays;
            public NativeStream SphereHits, PointHits;
            public NativeArray<BvhHit> RayHits;
            public NativeArray<bool> RayAnyHits;

            public QueryOutputs(Queries queries)
            {
                Spheres = new NativeArray<Sphere4>(queries.Spheres, Allocator.TempJob);
                Points = new NativeArray<double3>(queries.Points, Allocator.TempJob);
                Rays = new NativeArray<BvhRay>(queries.Rays, Allocator.TempJob);
                SphereHits = new NativeStream(QueryCount, Allocator.TempJob);
                PointHits = new NativeStream(QueryCount, Allocator.TempJob);
                RayHits = new NativeArray<BvhHit>(QueryCount, Allocator.TempJob);
                RayAnyHits = new NativeArray<bool>(QueryCount, Allocator.TempJob);
            }

            public void Dispose()
            {
                Spheres.Dispose(); Points.Dispose(); Rays.Dispose(); SphereHits.Dispose(); PointHits.Dispose(); RayHits.Dispose(); RayAnyHits.Dispose();
            }
        }

        private interface IManagedQueries
        {
            List<int> QuerySphere(Sphere4 s);
            List<int> QueryPoint(double3 p);
            int RayCast(BvhRay r, out double t);
        }

        private struct DynamicPrimitiveQueries<T, TOps> : IManagedQueries where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            public DynamicPrimitiveTree<T, TOps> Tree;

            public List<int> QuerySphere(Sphere4 s)
            {
                var v = new ListVisitor { Hits = new List<int>() };
                Tree.QuerySphere(s.X, s.Y, s.Z, s.R, ref v);
                return v.Hits;
            }

            public List<int> QueryPoint(double3 p)
            {
                var v = new ListVisitor { Hits = new List<int>() };
                Tree.QueryPoint(p.x, p.y, p.z, ref v);
                return v.Hits;
            }

            public int RayCast(BvhRay r, out double t) => Tree.RayCastClosest(r.ToRayQuery(), r.MaxDistance, out t);
        }

        private struct DynamicSphereQueries : IManagedQueries
        {
            public DynamicSphereTree Tree;

            public List<int> QuerySphere(Sphere4 s) => new DynamicPrimitiveQueries<Sphere4, SphereOps> { Tree = Tree }.QuerySphere(s);
            public List<int> QueryPoint(double3 p) => new DynamicPrimitiveQueries<Sphere4, SphereOps> { Tree = Tree }.QueryPoint(p);

            public int RayCast(BvhRay r, out double t) =>
                Tree.RayCastClosest(r.Origin.x, r.Origin.y, r.Origin.z, r.Direction.x, r.Direction.y, r.Direction.z, r.MaxDistance, out t);
        }

        private interface IManagedMixedQueries : IManagedQueries
        {
            int Nearest(double3 p, out double distance);
            int NearestK(Sphere4 q, BvhHit[] hits);
            HashSet<(int, int)> Pairs();
        }

        private struct FlatMixedQueries : IManagedMixedQueries
        {
            public FlatMixedBvh Tree;

            public List<int> QuerySphere(Sphere4 s)
            {
                var v = new ListVisitor { Hits = new List<int>() };
                Tree.QuerySphere(s.X, s.Y, s.Z, s.R, ref v);
                return v.Hits;
            }

            public List<int> QueryPoint(double3 p)
            {
                var v = new ListVisitor { Hits = new List<int>() };
                Tree.QueryPoint(p.x, p.y, p.z, ref v);
                return v.Hits;
            }

            public int RayCast(BvhRay r, out double t) => Tree.RayCastClosest(r.ToRayQuery(), r.MaxDistance, out t);
            public int Nearest(double3 p, out double distance) => Tree.Nearest(p.x, p.y, p.z, out distance);
            public int NearestK(Sphere4 q, BvhHit[] hits) => Tree.NearestK(q.X, q.Y, q.Z, hits, q.R);

            public HashSet<(int, int)> Pairs()
            {
                var v = new PairSetVisitor { Pairs = new HashSet<(int, int)>() };
                Tree.ForEachOverlappingPair(ref v);
                return v.Pairs;
            }
        }

        private struct DynamicMixedQueries : IManagedMixedQueries
        {
            public DynamicMixedTree Tree;

            public List<int> QuerySphere(Sphere4 s)
            {
                var v = new ListVisitor { Hits = new List<int>() };
                Tree.QuerySphere(s.X, s.Y, s.Z, s.R, ref v);
                return v.Hits;
            }

            public List<int> QueryPoint(double3 p)
            {
                var v = new ListVisitor { Hits = new List<int>() };
                Tree.QueryPoint(p.x, p.y, p.z, ref v);
                return v.Hits;
            }

            public int RayCast(BvhRay r, out double t) => Tree.RayCastClosest(r.ToRayQuery(), r.MaxDistance, out t);
            public int Nearest(double3 p, out double distance) => Tree.Nearest(p.x, p.y, p.z, out distance);
            public int NearestK(Sphere4 q, BvhHit[] hits) => Tree.NearestK(q.X, q.Y, q.Z, hits, q.R);

            public HashSet<(int, int)> Pairs()
            {
                var v = new PairSetVisitor { Pairs = new HashSet<(int, int)>() };
                Tree.ForEachOverlappingPair(ref v);
                return v.Pairs;
            }
        }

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

    /// <summary>Counts geometry calls that ran as managed code. Burst removes the counting, so it stays 0 in Burst jobs.</summary>
    public static class ManagedCallCounter
    {
        private static int s_Count;

        public static int Count => Volatile.Read(ref s_Count);

        public static void Reset() => Volatile.Write(ref s_Count, 0);

        [BurstDiscard]
        public static void Increment() => Interlocked.Increment(ref s_Count);
    }

    /// <summary>
    /// Forwards every call to <see cref="Inner"/> and reports calls that run as managed code to
    /// <see cref="ManagedCallCounter"/>. The results are those of <typeparamref name="TOps"/>.
    /// </summary>
    public struct ProbedOps<T, TOps> : IPrimitiveOps<T> where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        public TOps Inner;

        public void Grow(in T p, ref Box3 box) { ManagedCallCounter.Increment(); Inner.Grow(p, ref box); }
        public Box3 Bounds(in T p) { ManagedCallCounter.Increment(); return Inner.Bounds(p); }
        public void Centroid(in T p, out double x, out double y, out double z) { ManagedCallCounter.Increment(); Inner.Centroid(p, out x, out y, out z); }
        public Box3 FatBounds(in T p, double marginAbsolute, double marginRelative) { ManagedCallCounter.Increment(); return Inner.FatBounds(p, marginAbsolute, marginRelative); }
        public bool OverlapsSphere(in T p, double x, double y, double z, double r) { ManagedCallCounter.Increment(); return Inner.OverlapsSphere(p, x, y, z, r); }
        public bool ContainsPoint(in T p, double x, double y, double z) { ManagedCallCounter.Increment(); return Inner.ContainsPoint(p, x, y, z); }
        public double Ray(in T p, in RayQuery ray) { ManagedCallCounter.Increment(); return Inner.Ray(p, ray); }
        public double Distance(in T p, double x, double y, double z) { ManagedCallCounter.Increment(); return Inner.Distance(p, x, y, z); }
        public bool MayOverlap(in T p, in Box3 box) { ManagedCallCounter.Increment(); return Inner.MayOverlap(p, box); }
        public bool Overlaps(in T a, in T b) { ManagedCallCounter.Increment(); return Inner.Overlaps(a, b); }
    }

    /// <summary>
    /// Ops with context: triangles stored as three indices into a shared vertex buffer. Each call expands the triangle
    /// and forwards to <see cref="TriangleOps"/>, so the results equal a tree over the expanded triangles.
    /// </summary>
    public struct IndexedTriangleOps : IPrimitiveOps<int3>
    {
        [ReadOnly] public NativeArray<double3> Vertices;

        public Triangle Get(in int3 t)
        {
            double3 a = Vertices[t.x], b = Vertices[t.y], c = Vertices[t.z];
            return new Triangle(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z);
        }

        public void Grow(in int3 p, ref Box3 box) => new TriangleOps().Grow(Get(p), ref box);
        public Box3 Bounds(in int3 p) => new TriangleOps().Bounds(Get(p));
        public void Centroid(in int3 p, out double x, out double y, out double z) => new TriangleOps().Centroid(Get(p), out x, out y, out z);
        public Box3 FatBounds(in int3 p, double marginAbsolute, double marginRelative) => new TriangleOps().FatBounds(Get(p), marginAbsolute, marginRelative);
        public bool OverlapsSphere(in int3 p, double x, double y, double z, double r) => new TriangleOps().OverlapsSphere(Get(p), x, y, z, r);
        public bool ContainsPoint(in int3 p, double x, double y, double z) => false;
        public double Ray(in int3 p, in RayQuery ray) => new TriangleOps().Ray(Get(p), ray);
        public double Distance(in int3 p, double x, double y, double z) => new TriangleOps().Distance(Get(p), x, y, z);
        public bool MayOverlap(in int3 p, in Box3 box) => false;
        public bool Overlaps(in int3 a, in int3 b) => false;
    }

    /// <summary>Creates a proxy for each primitive, one of each type at a time, with its index in <see cref="Ids"/> as user data.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct MixedCreateJob : IJob
    {
        public NativeDynamicMixedTree Tree;
        [ReadOnly] public NativeArray<Sphere4> Spheres;
        [ReadOnly] public NativeArray<Aabb> Boxes;
        [ReadOnly] public NativeArray<Capsule> Capsules;
        [ReadOnly] public NativeArray<Triangle> Triangles;
        [ReadOnly] public NativeArray<Obb> Obbs;
        [WriteOnly] public NativeArray<int> Ids;

        public void Execute()
        {
            for (int i = 0; i < Spheres.Length; i++)
            {
                Ids[5 * i] = Tree.CreateProxy(Spheres[i], 5 * i);
                Ids[5 * i + 1] = Tree.CreateProxy(Boxes[i], 5 * i + 1);
                Ids[5 * i + 2] = Tree.CreateProxy(Capsules[i], 5 * i + 2);
                Ids[5 * i + 3] = Tree.CreateProxy(Triangles[i], 5 * i + 3);
                Ids[5 * i + 4] = Tree.CreateProxy(Obbs[i], 5 * i + 4);
            }
        }
    }

    /// <summary>Moves the proxies of <see cref="MixedCreateJob"/>. In every seventh group each proxy gets a primitive of the next type.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct MixedMoveJob : IJob
    {
        public NativeDynamicMixedTree Tree;
        [ReadOnly] public NativeArray<Sphere4> Spheres;
        [ReadOnly] public NativeArray<Aabb> Boxes;
        [ReadOnly] public NativeArray<Capsule> Capsules;
        [ReadOnly] public NativeArray<Triangle> Triangles;
        [ReadOnly] public NativeArray<Obb> Obbs;
        [ReadOnly] public NativeArray<int> Ids;

        public static int ShiftOf(int group) => group % 7 == 0 ? 1 : 0;

        public void Execute()
        {
            for (int i = 0; i < Spheres.Length; i++)
            {
                int shift = ShiftOf(i);
                Tree.MoveProxy(Ids[5 * i + shift], Spheres[i]);
                Tree.MoveProxy(Ids[5 * i + (1 + shift) % 5], Boxes[i]);
                Tree.MoveProxy(Ids[5 * i + (2 + shift) % 5], Capsules[i]);
                Tree.MoveProxy(Ids[5 * i + (3 + shift) % 5], Triangles[i]);
                Tree.MoveProxy(Ids[5 * i + (4 + shift) % 5], Obbs[i]);
            }
        }
    }
}
