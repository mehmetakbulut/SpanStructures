using Unity.Burst;
using Unity.Collections;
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
        public NativeFlatPrimitiveBvh<T, TOps> Tree;
        /// <summary>Must not be memory of <see cref="Tree"/>.</summary>
        [ReadOnly] public NativeArray<T> Input;

        public void Execute() => Tree.Build(Input.AsReadOnlySpan());
    }

    /// <summary>
    /// Runs <see cref="NativeFlatPrimitiveBvh{T, TOps}.Update(System.ReadOnlySpan{T}, double)"/>: refits, or rebuilds if the tree
    /// degraded or the input length changed. <see cref="NativeFlatPrimitiveBvh{T, TOps}.Rebuilds"/> counts the rebuilds.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhUpdateJob<T, TOps> : IJob where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        public NativeFlatPrimitiveBvh<T, TOps> Tree;
        /// <summary>The new primitives in input order. Must not be memory of <see cref="Tree"/>.</summary>
        [ReadOnly] public NativeArray<T> Input;
        /// <summary>Rebuild when the degradation exceeds this. 0, the default, means FlatSphereBvh.DefaultRebuildThreshold (1.5).</summary>
        public double RebuildThreshold;

        public void Execute() =>
            Tree.Update(Input.AsReadOnlySpan(), RebuildThreshold > 0 ? RebuildThreshold : FlatSphereBvh.DefaultRebuildThreshold);
    }

    /// <summary>
    /// Sphere queries in parallel. Create <see cref="Hits"/> from a NativeStream with Queries.Length buffers; foreach
    /// index q then holds the input indices (int) of the primitives overlapping query q, in traversal order.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhQuerySpheresJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
        [ReadOnly] public NativeArray<Sphere4> Queries;
        public NativeStream.Writer Hits;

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
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
        [ReadOnly] public NativeArray<double3> Points;
        public NativeStream.Writer Hits;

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
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
        [ReadOnly] public NativeArray<BvhRay> Rays;
        [WriteOnly] public NativeArray<BvhHit> Results;

        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            int hit = Tree.RayCastClosest(r.ToRayQuery(), r.MaxDistance, out double t);
            Results[index] = new BvhHit { Index = hit, Distance = t };
        }
    }

    /// <summary>Nearest-neighbor queries in parallel; <see cref="Results"/> needs Points.Length elements.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhNearestJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
        [ReadOnly] public NativeArray<double3> Points;
        [WriteOnly] public NativeArray<BvhHit> Results;

        public void Execute(int index)
        {
            double3 p = Points[index];
            int hit = Tree.Nearest(p.x, p.y, p.z, out double distance);
            Results[index] = new BvhHit { Index = hit, Distance = distance };
        }
    }

    /// <summary>Clears <see cref="Pairs"/> and fills it with every overlapping pair of input indices, each once.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhPairsJob<T, TOps> : IJob where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        [ReadOnly] public NativeFlatPrimitiveBvh<T, TOps> Tree;
        public NativeList<int2> Pairs;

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
        public NativeDynamicPrimitiveTree<T, TOps> Tree;
        [ReadOnly] public NativeArray<T> Primitives;
        /// <summary>One per primitive.</summary>
        [ReadOnly] public NativeArray<int> UserData;
        /// <summary>One per primitive.</summary>
        [WriteOnly] public NativeArray<int> Ids;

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
        public NativeDynamicPrimitiveTree<T, TOps> Tree;
        [ReadOnly] public NativeArray<int> Ids;
        /// <summary>One per id.</summary>
        [ReadOnly] public NativeArray<T> Primitives;

        public void Execute()
        {
            for (int i = 0; i < Ids.Length; i++) Tree.MoveProxy(Ids[i], Primitives[i]);
        }
    }

    /// <summary>Destroys the proxies in <see cref="Ids"/>, in order.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicTreeDestroyJob<T, TOps> : IJob where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        public NativeDynamicPrimitiveTree<T, TOps> Tree;
        [ReadOnly] public NativeArray<int> Ids;

        public void Execute()
        {
            for (int i = 0; i < Ids.Length; i++) Tree.DestroyProxy(Ids[i]);
        }
    }

    /// <summary>Sphere queries in parallel; foreach index q of <see cref="Hits"/> holds the user data of the proxies overlapping query q.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicTreeQuerySpheresJob<T, TOps> : IJobParallelFor where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        [ReadOnly] public NativeDynamicPrimitiveTree<T, TOps> Tree;
        [ReadOnly] public NativeArray<Sphere4> Queries;
        public NativeStream.Writer Hits;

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
        [ReadOnly] public NativeDynamicPrimitiveTree<T, TOps> Tree;
        [ReadOnly] public NativeArray<double3> Points;
        public NativeStream.Writer Hits;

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
        [ReadOnly] public NativeDynamicPrimitiveTree<T, TOps> Tree;
        [ReadOnly] public NativeArray<BvhRay> Rays;
        [WriteOnly] public NativeArray<BvhHit> Results;

        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            int hit = Tree.RayCastClosest(r.ToRayQuery(), r.MaxDistance, out double t);
            Results[index] = new BvhHit { Index = hit, Distance = t };
        }
    }
}
