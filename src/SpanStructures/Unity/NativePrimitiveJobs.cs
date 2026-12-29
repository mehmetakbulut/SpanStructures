using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;

namespace SpanStructures
{
    // The jobs of NativeSphereJobs.cs for any primitive, over NativeFlatPrimitiveBvh<T, TOps> and NativeDynamicPrimitiveTree<T, TOps>, with
    // the same inputs and outputs. Each job uses the tree's ops, so ops with context work unchanged. The results equal
    // FlatPrimitiveBvh<T, TOps> and DynamicPrimitiveTree<T, TOps> on the same input.
    //
    // Burst compiles a generic job for the type arguments it finds in a non-generic method that creates it, such as
    // new FlatBvhBuildJob<Aabb, AabbOps> { ... }.Schedule(). If the job is created inside a generic method, or is
    // scheduled from Burst code, name each combination once with [assembly: RegisterGenericJobType(typeof(...))] so
    // that Burst finds it.

    /// <summary>Builds <see cref="Tree"/> over <see cref="Input"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhBuildJob<T, TOps> : IJob where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to build.</summary>
        public NativeFlatPrimitiveBvh<T, TOps> Tree;
        /// <summary>Must not be memory of <see cref="Tree"/>.</summary>
        [ReadOnly] public NativeArray<T> Input;

        /// <inheritdoc/>
        public void Execute() => Tree.Build(Input.AsReadOnlySpan());
    }

    /// <summary>
    /// Runs <see cref="NativeFlatPrimitiveBvh{T, TOps}.Update(System.ReadOnlySpan{T}, double)"/>: refits, or rebuilds if the tree
    /// degraded or the input length changed. <see cref="NativeFlatPrimitiveBvh{T, TOps}.Rebuilds"/> counts the rebuilds.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhUpdateJob<T, TOps> : IJob where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to update.</summary>
        public NativeFlatPrimitiveBvh<T, TOps> Tree;
        /// <summary>The new primitives in input order. Must not be memory of <see cref="Tree"/>.</summary>
        [ReadOnly] public NativeArray<T> Input;
        /// <summary>Rebuild when the degradation exceeds this. 0, the default, means FlatBvh.DefaultRebuildThreshold (1.5).</summary>
        public double RebuildThreshold;

        /// <inheritdoc/>
        public void Execute() =>
            Tree.Update(Input.AsReadOnlySpan(), RebuildThreshold > 0 ? RebuildThreshold : FlatBvh.DefaultRebuildThreshold);
    }

    /// <summary>
    /// Sphere queries in parallel. Create <see cref="Hits"/> from a NativeStream with Queries.Length buffers; foreach
    /// index q then holds the input indices (int) of the primitives overlapping query q, in traversal order.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhQuerySpheresJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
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

    /// <summary>Point queries in parallel; the output is laid out as in <see cref="FlatBvhQuerySpheresJob{T, TOps}"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhQueryPointsJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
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
    public struct FlatBvhRayCastJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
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
    public struct FlatBvhRayCastAnyJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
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
    public struct FlatBvhNearestJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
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
    public struct FlatBvhNearestKJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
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

    /// <summary>Clears <see cref="Pairs"/> and fills it with every overlapping pair of input indices, each once.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhPairsJob<T, TOps> : IJob where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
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

    /// <summary>
    /// Creates a proxy for every element of <see cref="Primitives"/>, in order, with the user data of the same element,
    /// and writes its id to the same element of <see cref="Ids"/>. The ids are those
    /// <see cref="DynamicPrimitiveTree{T, TOps}"/> returns for the same calls. Grows the tree as needed.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicTreeCreateJob<T, TOps> : IJob where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to add the proxies to.</summary>
        public NativeDynamicPrimitiveTree<T, TOps> Tree;
        /// <summary>The primitives to create proxies for.</summary>
        [ReadOnly] public NativeArray<T> Primitives;
        /// <summary>One per primitive.</summary>
        [ReadOnly] public NativeArray<int> UserData;
        /// <summary>One per primitive.</summary>
        [WriteOnly] public NativeArray<int> Ids;

        /// <inheritdoc/>
        public void Execute()
        {
            for (int i = 0; i < Primitives.Length; i++) Ids[i] = Tree.CreateProxy(Primitives[i], UserData[i]);
        }
    }

    /// <summary>
    /// Moves proxy Ids[i] to Primitives[i], in order; <see cref="NativeDynamicPrimitiveTree{T, TOps}.Reinserts"/> counts the
    /// moves that reinserted.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicTreeMoveJob<T, TOps> : IJob where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree that holds the proxies.</summary>
        public NativeDynamicPrimitiveTree<T, TOps> Tree;
        /// <summary>Ids of the proxies to move.</summary>
        [ReadOnly] public NativeArray<int> Ids;
        /// <summary>One per id.</summary>
        [ReadOnly] public NativeArray<T> Primitives;

        /// <inheritdoc/>
        public void Execute()
        {
            for (int i = 0; i < Ids.Length; i++) Tree.MoveProxy(Ids[i], Primitives[i]);
        }
    }

    /// <summary>Destroys the proxies in <see cref="Ids"/>, in order.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicTreeDestroyJob<T, TOps> : IJob where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to remove the proxies from.</summary>
        public NativeDynamicPrimitiveTree<T, TOps> Tree;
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
    public struct DynamicTreeQuerySpheresJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicPrimitiveTree<T, TOps> Tree;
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

    /// <summary>Point queries in parallel; the output is laid out as in <see cref="DynamicTreeQuerySpheresJob{T, TOps}"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicTreeQueryPointsJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicPrimitiveTree<T, TOps> Tree;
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
    public struct DynamicTreeRayCastJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicPrimitiveTree<T, TOps> Tree;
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
    public struct DynamicTreeRayCastAnyJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicPrimitiveTree<T, TOps> Tree;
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
    public struct DynamicTreeNearestJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicPrimitiveTree<T, TOps> Tree;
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
    public struct DynamicTreeNearestKJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicPrimitiveTree<T, TOps> Tree;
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
    public struct DynamicTreePairsJob<T, TOps> : IJob where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicPrimitiveTree<T, TOps> Tree;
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
