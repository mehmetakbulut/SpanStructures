using Unity.Burst;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using Unity.Jobs;
using Unity.Mathematics;

namespace SpanStructures
{
    // Ready-made Burst jobs over NativeFlatSphereBvh and NativeDynamicSphereTree. FloatMode.Strict keeps Burst's double arithmetic
    // identical to the managed code, so a tree built in a job equals one built by FlatSphereBvh from the same input.
    // Query jobs read the tree through a [ReadOnly] field, so several of them can run at once. For custom visitors,
    // call the tree's query methods from your own job instead. The jobs here take the sphere trees; NativePrimitiveJobs.cs
    // has the same jobs for any primitive.

    /// <summary>Builds <see cref="Tree"/> over <see cref="Input"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatSphereBvhBuildJob : IJob
    {
        /// <summary>The tree to build.</summary>
        public NativeFlatSphereBvh Tree;
        /// <summary>Must not be memory of <see cref="Tree"/>.</summary>
        [ReadOnly] public NativeArray<Sphere4> Input;

        /// <inheritdoc/>
        public void Execute() => Tree.Build(Input.AsReadOnlySpan());
    }

    /// <summary>
    /// Runs <see cref="NativeFlatSphereBvh.Update(System.ReadOnlySpan{Sphere4}, double)"/>: refits, or rebuilds if the tree
    /// degraded or the input length changed. <see cref="NativeFlatSphereBvh.Rebuilds"/> counts the rebuilds.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatSphereBvhUpdateJob : IJob
    {
        /// <summary>The tree to update.</summary>
        public NativeFlatSphereBvh Tree;
        /// <summary>The new spheres in input order. Must not be memory of <see cref="Tree"/>.</summary>
        [ReadOnly] public NativeArray<Sphere4> Input;
        /// <summary>Rebuild when the degradation exceeds this. 0, the default, means FlatBvh.DefaultRebuildThreshold (1.5).</summary>
        public double RebuildThreshold;

        /// <inheritdoc/>
        public void Execute() =>
            Tree.Update(Input.AsReadOnlySpan(), RebuildThreshold > 0 ? RebuildThreshold : FlatBvh.DefaultRebuildThreshold);
    }

    /// <summary>
    /// Sphere queries in parallel. Create <see cref="Hits"/> from a NativeStream with Queries.Length buffers; foreach
    /// index q then holds the input indices (int) overlapping query q, in traversal order.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatSphereBvhQuerySpheresJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatSphereBvh Tree;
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

    /// <summary>Point queries in parallel; the output is laid out as in <see cref="FlatSphereBvhQuerySpheresJob"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatSphereBvhQueryPointsJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatSphereBvh Tree;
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
    public struct FlatSphereBvhRayCastJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatSphereBvh Tree;
        /// <summary>The rays, one per job index.</summary>
        [ReadOnly] public NativeArray<BvhRay> Rays;
        /// <summary>The closest hit of each ray.</summary>
        [WriteOnly] public NativeArray<BvhHit> Results;

        /// <summary>Casts ray <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            int hit = Tree.RayCastClosest(r.Origin.x, r.Origin.y, r.Origin.z, r.Direction.x, r.Direction.y, r.Direction.z, r.MaxDistance, out double t);
            Results[index] = new BvhHit { Index = hit, Distance = t };
        }
    }

    /// <summary>
    /// Any-hit ray casts in parallel, for example line-of-sight tests: whether each ray hits a sphere within its MaxDistance.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatSphereBvhRayCastAnyJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatSphereBvh Tree;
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
    public struct FlatSphereBvhNearestJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatSphereBvh Tree;
        /// <summary>The query points, one per job index.</summary>
        [ReadOnly] public NativeArray<double3> Points;
        /// <summary>The nearest sphere of each point.</summary>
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
    /// K-nearest queries in parallel: for each query, the <see cref="K"/> spheres nearest to its point, nearest first,
    /// none farther than its limit.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatSphereBvhNearestKJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatSphereBvh Tree;
        /// <summary>One per job index: X, Y, Z is the point and R the largest distance, double.PositiveInfinity for no limit.</summary>
        [ReadOnly] public NativeArray<Sphere4> Queries;
        /// <summary>Number of spheres to find per query.</summary>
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
    public struct FlatSphereBvhPairsJob : IJob
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeFlatSphereBvh Tree;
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

    /// <summary>Sphere queries in parallel; foreach index q of <see cref="Hits"/> holds the user data of the proxies overlapping query q.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicSphereTreeQuerySpheresJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicSphereTree Tree;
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

    /// <summary>Point queries in parallel; the output is laid out as in <see cref="DynamicSphereTreeQuerySpheresJob"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicSphereTreeQueryPointsJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicSphereTree Tree;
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
    public struct DynamicSphereTreeRayCastJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicSphereTree Tree;
        /// <summary>The rays, one per job index.</summary>
        [ReadOnly] public NativeArray<BvhRay> Rays;
        /// <summary>The closest hit of each ray; needs Rays.Length elements.</summary>
        [WriteOnly] public NativeArray<BvhHit> Results;

        /// <summary>Casts ray <paramref name="index"/>.</summary>
        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            int hit = Tree.RayCastClosest(r.Origin.x, r.Origin.y, r.Origin.z, r.Direction.x, r.Direction.y, r.Direction.z, r.MaxDistance, out double t);
            Results[index] = new BvhHit { Index = hit, Distance = t };
        }
    }

    /// <summary>
    /// Any-hit ray casts in parallel, for example line-of-sight tests: whether each ray hits a sphere within its MaxDistance.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicSphereTreeRayCastAnyJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicSphereTree Tree;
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
    public struct DynamicSphereTreeNearestJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicSphereTree Tree;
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
    public struct DynamicSphereTreeNearestKJob : IJobParallelFor
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicSphereTree Tree;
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
    public struct DynamicSphereTreePairsJob : IJob
    {
        /// <summary>The tree to query.</summary>
        [ReadOnly] public NativeDynamicSphereTree Tree;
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
    /// and writes its id to the same element of <see cref="Ids"/>. The ids are those <see cref="DynamicSphereTree"/>
    /// returns for the same calls. Grows the tree as needed.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicSphereTreeCreateJob : IJob
    {
        /// <summary>The tree to add the proxies to.</summary>
        public NativeDynamicSphereTree Tree;
        /// <summary>The spheres to create proxies for.</summary>
        [ReadOnly] public NativeArray<Sphere4> Primitives;
        /// <summary>One per sphere.</summary>
        [ReadOnly] public NativeArray<int> UserData;
        /// <summary>One per sphere.</summary>
        [WriteOnly] public NativeArray<int> Ids;

        /// <inheritdoc/>
        public void Execute()
        {
            for (int i = 0; i < Primitives.Length; i++) Ids[i] = Tree.CreateProxy(Primitives[i], UserData[i]);
        }
    }

    /// <summary>
    /// Moves proxy Ids[i] to Primitives[i], in order; <see cref="NativeDynamicSphereTree.Reinserts"/> counts the moves that
    /// reinserted.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicSphereTreeMoveJob : IJob
    {
        /// <summary>The tree that holds the proxies.</summary>
        public NativeDynamicSphereTree Tree;
        /// <summary>Ids of the proxies to move.</summary>
        [ReadOnly] public NativeArray<int> Ids;
        /// <summary>One per id.</summary>
        [ReadOnly] public NativeArray<Sphere4> Primitives;

        /// <inheritdoc/>
        public void Execute()
        {
            for (int i = 0; i < Ids.Length; i++) Tree.MoveProxy(Ids[i], Primitives[i]);
        }
    }

    /// <summary>Destroys the proxies in <see cref="Ids"/>, in order.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicSphereTreeDestroyJob : IJob
    {
        /// <summary>The tree to remove the proxies from.</summary>
        public NativeDynamicSphereTree Tree;
        /// <summary>Ids of the proxies to destroy.</summary>
        [ReadOnly] public NativeArray<int> Ids;

        /// <inheritdoc/>
        public void Execute()
        {
            for (int i = 0; i < Ids.Length; i++) Tree.DestroyProxy(Ids[i]);
        }
    }
}
