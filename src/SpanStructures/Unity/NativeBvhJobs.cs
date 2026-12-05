using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;
using Unity.Mathematics;

namespace SpanStructures
{
    // Ready-made Burst jobs over NativeFlatBvh and NativeDynamicTree. FloatMode.Strict keeps Burst's double arithmetic
    // identical to the managed code, so a tree built in a job equals one built by FlatSphereBvh from the same input.
    // Query jobs read the tree through a [ReadOnly] field, so several of them can run at once. For custom visitors,
    // call the tree's query methods from your own job instead.

    /// <summary>Builds <see cref="Tree"/> over <see cref="Input"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhBuildJob : IJob
    {
        public NativeFlatBvh Tree;
        /// <summary>Must not be memory of <see cref="Tree"/>.</summary>
        [ReadOnly] public NativeArray<Sphere4> Input;

        public void Execute() => Tree.Build(Input.AsReadOnlySpan());
    }

    /// <summary>
    /// Runs <see cref="NativeFlatBvh.Update(System.ReadOnlySpan{Sphere4}, double)"/>: refits, or rebuilds if the tree
    /// degraded or the input length changed. <see cref="NativeFlatBvh.Rebuilds"/> counts the rebuilds.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhUpdateJob : IJob
    {
        public NativeFlatBvh Tree;
        /// <summary>The new spheres in input order. Must not be memory of <see cref="Tree"/>.</summary>
        [ReadOnly] public NativeArray<Sphere4> Input;
        /// <summary>Rebuild when the degradation exceeds this. 0, the default, means FlatSphereBvh.DefaultRebuildThreshold (1.5).</summary>
        public double RebuildThreshold;

        public void Execute() =>
            Tree.Update(Input.AsReadOnlySpan(), RebuildThreshold > 0 ? RebuildThreshold : FlatSphereBvh.DefaultRebuildThreshold);
    }

    /// <summary>
    /// Sphere queries in parallel. Create <see cref="Hits"/> from a NativeStream with Queries.Length buffers; foreach
    /// index q then holds the input indices (int) overlapping query q, in traversal order.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhQuerySpheresJob : IJobParallelFor
    {
        [ReadOnly] public NativeFlatBvh Tree;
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

    /// <summary>Point queries in parallel; the output is laid out as in <see cref="FlatBvhQuerySpheresJob"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhQueryPointsJob : IJobParallelFor
    {
        [ReadOnly] public NativeFlatBvh Tree;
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
    public struct FlatBvhRayCastJob : IJobParallelFor
    {
        [ReadOnly] public NativeFlatBvh Tree;
        [ReadOnly] public NativeArray<BvhRay> Rays;
        [WriteOnly] public NativeArray<BvhHit> Results;

        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            int hit = Tree.RayCastClosest(r.Origin.x, r.Origin.y, r.Origin.z, r.Direction.x, r.Direction.y, r.Direction.z, r.MaxDistance, out double t);
            Results[index] = new BvhHit { Index = hit, Distance = t };
        }
    }

    /// <summary>Nearest-neighbor queries in parallel; <see cref="Results"/> needs Points.Length elements.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatBvhNearestJob : IJobParallelFor
    {
        [ReadOnly] public NativeFlatBvh Tree;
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
    public struct FlatBvhPairsJob : IJob
    {
        [ReadOnly] public NativeFlatBvh Tree;
        public NativeList<int2> Pairs;

        public void Execute()
        {
            Pairs.Clear();
            var visitor = new NativeListPairVisitor { Pairs = Pairs };
            Tree.ForEachOverlappingPair(ref visitor);
        }
    }

    /// <summary>Sphere queries in parallel; foreach index q of <see cref="Hits"/> holds the user data of the proxies overlapping query q.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicTreeQuerySpheresJob : IJobParallelFor
    {
        [ReadOnly] public NativeDynamicTree Tree;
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

    /// <summary>Point queries in parallel; the output is laid out as in <see cref="DynamicTreeQuerySpheresJob"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicTreeQueryPointsJob : IJobParallelFor
    {
        [ReadOnly] public NativeDynamicTree Tree;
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
    public struct DynamicTreeRayCastJob : IJobParallelFor
    {
        [ReadOnly] public NativeDynamicTree Tree;
        [ReadOnly] public NativeArray<BvhRay> Rays;
        [WriteOnly] public NativeArray<BvhHit> Results;

        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            int hit = Tree.RayCastClosest(r.Origin.x, r.Origin.y, r.Origin.z, r.Direction.x, r.Direction.y, r.Direction.z, r.MaxDistance, out double t);
            Results[index] = new BvhHit { Index = hit, Distance = t };
        }
    }
}
