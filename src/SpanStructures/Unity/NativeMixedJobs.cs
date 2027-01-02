using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;

namespace SpanStructures
{
    // The jobs of NativePrimitiveJobs.cs over NativeFlatMixedBvh and NativeDynamicMixedTree, with the same outputs. They
    // are not generic, so Burst needs no registration. To create or move proxies, call the tree's methods from your own
    // job: one job can then handle every type.

    /// <summary>
    /// Builds <see cref="Tree"/>. The job system needs every array to be created: give a type the scene does not have an
    /// array of length 0.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatMixedBvhBuildJob : IJob
    {
        /// <summary>The tree to build.</summary>
        public NativeFlatMixedBvh Tree;
        /// <summary>The spheres, in input order.</summary>
        [ReadOnly] public NativeArray<Sphere4> Spheres;
        /// <summary>The axis-aligned boxes, in input order.</summary>
        [ReadOnly] public NativeArray<Aabb> Boxes;
        /// <summary>The capsules, in input order.</summary>
        [ReadOnly] public NativeArray<Capsule> Capsules;
        /// <summary>The triangles, in input order.</summary>
        [ReadOnly] public NativeArray<Triangle> Triangles;
        /// <summary>The oriented boxes, in input order.</summary>
        [ReadOnly] public NativeArray<Obb> Obbs;

        /// <inheritdoc/>
        public void Execute() =>
            Tree.Build(Spheres.AsReadOnlySpan(), Boxes.AsReadOnlySpan(), Capsules.AsReadOnlySpan(), Triangles.AsReadOnlySpan(), Obbs.AsReadOnlySpan());
    }

    /// <summary>
    /// Runs <see cref="NativeFlatMixedBvh.Update"/>: refits, or rebuilds if the tree degraded or the number of primitives of
    /// a type changed. The arrays follow the rule of <see cref="FlatMixedBvhBuildJob"/>.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatMixedBvhUpdateJob : IJob
    {
        /// <summary>The tree to update.</summary>
        public NativeFlatMixedBvh Tree;
        /// <summary>The spheres, in input order.</summary>
        [ReadOnly] public NativeArray<Sphere4> Spheres;
        /// <summary>The axis-aligned boxes, in input order.</summary>
        [ReadOnly] public NativeArray<Aabb> Boxes;
        /// <summary>The capsules, in input order.</summary>
        [ReadOnly] public NativeArray<Capsule> Capsules;
        /// <summary>The triangles, in input order.</summary>
        [ReadOnly] public NativeArray<Triangle> Triangles;
        /// <summary>The oriented boxes, in input order.</summary>
        [ReadOnly] public NativeArray<Obb> Obbs;
        /// <summary>Rebuild when the degradation exceeds this. 0, the default, means FlatBvh.DefaultRebuildThreshold (1.5).</summary>
        public double RebuildThreshold;

        /// <inheritdoc/>
        public void Execute() =>
            Tree.Update(Spheres.AsReadOnlySpan(), Boxes.AsReadOnlySpan(), Capsules.AsReadOnlySpan(), Triangles.AsReadOnlySpan(), Obbs.AsReadOnlySpan(),
                        RebuildThreshold > 0 ? RebuildThreshold : FlatBvh.DefaultRebuildThreshold);
    }

    /// <summary>
    /// Sphere queries in parallel. Create <see cref="Hits"/> from a NativeStream with Queries.Length buffers; foreach
    /// index q then holds the <see cref="PrimitiveId"/> values (int) of the primitives overlapping query q, in traversal order.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatMixedBvhQuerySpheresJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatMixedBvh Tree;
        /// <summary>The query spheres, one per job index.</summary>
        [ReadOnly] public NativeArray<Sphere4> Queries;
        /// <summary>Writer of a NativeStream with Queries.Length buffers.</summary>
        public NativeStream.Writer Hits;

        /// <summary>Runs query <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            Sphere4 q = Queries[index];
            var visitor = new NativeStreamHitVisitor { Writer = Hits };
            visitor.Writer.BeginForEachIndex(index);
            Tree.QuerySphere(q.X, q.Y, q.Z, q.R, ref visitor);
            visitor.Writer.EndForEachIndex();
        }
    }

    /// <summary>Point queries in parallel; the output is laid out as in <see cref="FlatMixedBvhQuerySpheresJob"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatMixedBvhQueryPointsJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatMixedBvh Tree;
        /// <summary>The query points, one per job index.</summary>
        [ReadOnly] public NativeArray<double3> Points;
        /// <summary>Writer of a NativeStream with Points.Length buffers.</summary>
        public NativeStream.Writer Hits;

        /// <summary>Runs query <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            double3 p = Points[index];
            var visitor = new NativeStreamHitVisitor { Writer = Hits };
            visitor.Writer.BeginForEachIndex(index);
            Tree.QueryPoint(p.x, p.y, p.z, ref visitor);
            visitor.Writer.EndForEachIndex();
        }
    }

    /// <summary>Closest-hit ray casts in parallel; <see cref="Results"/> needs Rays.Length elements.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatMixedBvhRayCastJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatMixedBvh Tree;
        /// <summary>The rays, one per job index.</summary>
        [ReadOnly] public NativeArray<BvhRay> Rays;
        /// <summary>The closest hit of each ray.</summary>
        [WriteOnly] public NativeArray<BvhHit> Results;

        /// <summary>Casts ray <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            int hit = Tree.RayCastClosest(r.ToRayQuery(), r.MaxDistance, out double t);
            Results[index] = new BvhHit { Index = hit, Distance = t };
        }
    }

    /// <summary>
    /// Any-hit ray casts in parallel, for example line-of-sight tests: whether each ray hits a primitive within its MaxDistance.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatMixedBvhRayCastAnyJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatMixedBvh Tree;
        /// <summary>The rays, one per job index.</summary>
        [ReadOnly] public NativeArray<BvhRay> Rays;
        /// <summary>True for each ray that hits; needs Rays.Length elements.</summary>
        [WriteOnly] public NativeArray<bool> Results;

        /// <summary>Casts ray <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            Results[index] = Tree.RayCastAny(r.ToRayQuery(), r.MaxDistance);
        }
    }

    /// <summary>Nearest-neighbor queries in parallel; <see cref="Results"/> needs Points.Length elements.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatMixedBvhNearestJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatMixedBvh Tree;
        /// <summary>The query points, one per job index.</summary>
        [ReadOnly] public NativeArray<double3> Points;
        /// <summary>The nearest primitive of each point.</summary>
        [WriteOnly] public NativeArray<BvhHit> Results;

        /// <summary>Runs query <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            double3 p = Points[index];
            int hit = Tree.Nearest(p.x, p.y, p.z, out double distance);
            Results[index] = new BvhHit { Index = hit, Distance = distance };
        }
    }

    /// <summary>
    /// K-nearest queries in parallel: for each query, the <see cref="K"/> primitives nearest to its point, nearest first,
    /// none farther than its limit.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatMixedBvhNearestKJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatMixedBvh Tree;
        /// <summary>One per job index: X, Y, Z is the point and R the largest distance, double.PositiveInfinity for no limit.</summary>
        [ReadOnly] public NativeArray<Sphere4> Queries;
        /// <summary>Number of primitives to find per query.</summary>
        public int K;
        /// <summary>
        /// Needs Queries.Length * K elements. Query q writes elements q * K to q * K + K - 1; where it finds fewer than K,
        /// the rest have <see cref="BvhHit.Index"/> -1 and an infinite distance.
        /// </summary>
        [NativeDisableParallelForRestriction] public NativeArray<BvhHit> Results;

        /// <summary>Runs query <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            if (K <= 0) return;
            Sphere4 q = Queries[index];
            System.Span<BvhHit> hits = Results.AsSpan().Slice(index * K, K);
            int count = Tree.NearestK(q.X, q.Y, q.Z, hits, q.R);
            for (int i = count; i < K; i++) hits[i] = new BvhHit { Index = -1, Distance = double.PositiveInfinity };
        }
    }

    /// <summary>Clears <see cref="Pairs"/> and fills it with every overlapping pair of <see cref="PrimitiveId"/> values, each once.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatMixedBvhPairsJob : IJob
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatMixedBvh Tree;
        /// <summary>The output list; it grows as needed.</summary>
        public NativeList<int2> Pairs;

        /// <inheritdoc/>
        public void Execute()
        {
            Pairs.Clear();
            var visitor = new NativeListPairVisitor { Pairs = Pairs };
            Tree.ForEachOverlappingPair(ref visitor);
        }
    }

    /// <summary>Destroys the proxies in <see cref="Ids"/>, in order.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicMixedTreeDestroyJob : IJob
    {
        /// <summary>The tree to remove the proxies from.</summary>
        public NativeDynamicMixedTree Tree;
        /// <summary>Ids of the proxies to destroy.</summary>
        [ReadOnly] public NativeArray<int> Ids;

        /// <inheritdoc/>
        public void Execute()
        {
            for (int i = 0; i < Ids.Length; i++) Tree.DestroyProxy(Ids[i]);
        }
    }

    /// <summary>Sphere queries in parallel; foreach index q of <see cref="Hits"/> holds the user data of the proxies overlapping query q.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicMixedTreeQuerySpheresJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicMixedTree Tree;
        /// <summary>The query spheres, one per job index.</summary>
        [ReadOnly] public NativeArray<Sphere4> Queries;
        /// <summary>Writer of a NativeStream with Queries.Length buffers.</summary>
        public NativeStream.Writer Hits;

        /// <summary>Runs query <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            Sphere4 q = Queries[index];
            var visitor = new NativeStreamHitVisitor { Writer = Hits };
            visitor.Writer.BeginForEachIndex(index);
            Tree.QuerySphere(q.X, q.Y, q.Z, q.R, ref visitor);
            visitor.Writer.EndForEachIndex();
        }
    }

    /// <summary>Point queries in parallel; the output is laid out as in <see cref="DynamicMixedTreeQuerySpheresJob"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicMixedTreeQueryPointsJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicMixedTree Tree;
        /// <summary>The query points, one per job index.</summary>
        [ReadOnly] public NativeArray<double3> Points;
        /// <summary>Writer of a NativeStream with Points.Length buffers.</summary>
        public NativeStream.Writer Hits;

        /// <summary>Runs query <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            double3 p = Points[index];
            var visitor = new NativeStreamHitVisitor { Writer = Hits };
            visitor.Writer.BeginForEachIndex(index);
            Tree.QueryPoint(p.x, p.y, p.z, ref visitor);
            visitor.Writer.EndForEachIndex();
        }
    }

    /// <summary>Closest-hit ray casts in parallel; <see cref="BvhHit.Index"/> is the proxy's user data.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicMixedTreeRayCastJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicMixedTree Tree;
        /// <summary>The rays, one per job index.</summary>
        [ReadOnly] public NativeArray<BvhRay> Rays;
        /// <summary>The closest hit of each ray; needs Rays.Length elements.</summary>
        [WriteOnly] public NativeArray<BvhHit> Results;

        /// <summary>Casts ray <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            int hit = Tree.RayCastClosest(r.ToRayQuery(), r.MaxDistance, out double t);
            Results[index] = new BvhHit { Index = hit, Distance = t };
        }
    }

    /// <summary>
    /// Any-hit ray casts in parallel, for example line-of-sight tests: whether each ray hits a primitive within its MaxDistance.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicMixedTreeRayCastAnyJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicMixedTree Tree;
        /// <summary>The rays, one per job index.</summary>
        [ReadOnly] public NativeArray<BvhRay> Rays;
        /// <summary>True for each ray that hits; needs Rays.Length elements.</summary>
        [WriteOnly] public NativeArray<bool> Results;

        /// <summary>Casts ray <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            Results[index] = Tree.RayCastAny(r.ToRayQuery(), r.MaxDistance);
        }
    }

    /// <summary>Nearest-neighbor queries in parallel; <see cref="BvhHit.Index"/> is the proxy's user data, or -1 for none.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicMixedTreeNearestJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicMixedTree Tree;
        /// <summary>The query points, one per job index.</summary>
        [ReadOnly] public NativeArray<double3> Points;
        /// <summary>The nearest proxy of each point; needs Points.Length elements.</summary>
        [WriteOnly] public NativeArray<BvhHit> Results;

        /// <summary>Runs query <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            double3 p = Points[index];
            int hit = Tree.Nearest(p.x, p.y, p.z, out double distance);
            Results[index] = new BvhHit { Index = hit, Distance = distance };
        }
    }

    /// <summary>
    /// K-nearest queries in parallel: for each query, the <see cref="K"/> proxies nearest to its point, nearest first, none
    /// farther than its limit. <see cref="BvhHit.Index"/> is the proxy's user data.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicMixedTreeNearestKJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicMixedTree Tree;
        /// <summary>One per job index: X, Y, Z is the point and R the largest distance, double.PositiveInfinity for no limit.</summary>
        [ReadOnly] public NativeArray<Sphere4> Queries;
        /// <summary>Number of proxies to find per query.</summary>
        public int K;
        /// <summary>
        /// Needs Queries.Length * K elements. Query q writes elements q * K to q * K + K - 1; where it finds fewer than K,
        /// the rest have <see cref="BvhHit.Index"/> -1 and an infinite distance.
        /// </summary>
        [NativeDisableParallelForRestriction] public NativeArray<BvhHit> Results;

        /// <summary>Runs query <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            if (K <= 0) return;
            Sphere4 q = Queries[index];
            System.Span<BvhHit> hits = Results.AsSpan().Slice(index * K, K);
            int count = Tree.NearestK(q.X, q.Y, q.Z, hits, q.R);
            for (int i = count; i < K; i++) hits[i] = new BvhHit { Index = -1, Distance = double.PositiveInfinity };
        }
    }

    /// <summary>Clears <see cref="Pairs"/> and fills it with the user data of every overlapping pair of proxies, each pair once.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicMixedTreePairsJob : IJob
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicMixedTree Tree;
        /// <summary>The output list; it grows as needed.</summary>
        public NativeList<int2> Pairs;

        /// <inheritdoc/>
        public void Execute()
        {
            Pairs.Clear();
            var visitor = new NativeListPairVisitor { Pairs = Pairs };
            Tree.ForEachOverlappingPair(ref visitor);
        }
    }
}
