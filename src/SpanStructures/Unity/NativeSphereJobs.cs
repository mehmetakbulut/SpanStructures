using Unity.Burst;
using Unity.Collections;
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
        public NativeFlatSphereBvh Tree;
        /// <summary>Must not be memory of <see cref="Tree"/>.</summary>
        [ReadOnly] public NativeArray<Sphere4> Input;

        public void Execute() => Tree.Build(Input.AsReadOnlySpan());
    }

    /// <summary>
    /// Runs <see cref="NativeFlatSphereBvh.Update(System.ReadOnlySpan{Sphere4}, double)"/>: refits, or rebuilds if the tree
    /// degraded or the input length changed. <see cref="NativeFlatSphereBvh.Rebuilds"/> counts the rebuilds.
    /// </summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatSphereBvhUpdateJob : IJob
    {
        public NativeFlatSphereBvh Tree;
        /// <summary>The new spheres in input order. Must not be memory of <see cref="Tree"/>.</summary>
        [ReadOnly] public NativeArray<Sphere4> Input;
        /// <summary>Rebuild when the degradation exceeds this. 0, the default, means FlatBvh.DefaultRebuildThreshold (1.5).</summary>
        public double RebuildThreshold;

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
        [ReadOnly] public NativeFlatSphereBvh Tree;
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

    /// <summary>Point queries in parallel; the output is laid out as in <see cref="FlatSphereBvhQuerySpheresJob"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct FlatSphereBvhQueryPointsJob : IJobParallelFor
    {
        [ReadOnly] public NativeFlatSphereBvh Tree;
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
    public struct FlatSphereBvhRayCastJob : IJobParallelFor
    {
        [ReadOnly] public NativeFlatSphereBvh Tree;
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
    public struct FlatSphereBvhNearestJob : IJobParallelFor
    {
        [ReadOnly] public NativeFlatSphereBvh Tree;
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
    public struct FlatSphereBvhPairsJob : IJob
    {
        [ReadOnly] public NativeFlatSphereBvh Tree;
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
    public struct DynamicSphereTreeQuerySpheresJob : IJobParallelFor
    {
        [ReadOnly] public NativeDynamicSphereTree Tree;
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

    /// <summary>Point queries in parallel; the output is laid out as in <see cref="DynamicSphereTreeQuerySpheresJob"/>.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicSphereTreeQueryPointsJob : IJobParallelFor
    {
        [ReadOnly] public NativeDynamicSphereTree Tree;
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
    public struct DynamicSphereTreeRayCastJob : IJobParallelFor
    {
        [ReadOnly] public NativeDynamicSphereTree Tree;
        [ReadOnly] public NativeArray<BvhRay> Rays;
        [WriteOnly] public NativeArray<BvhHit> Results;

        public void Execute(int index)
        {
            BvhRay r = Rays[index];
            int hit = Tree.RayCastClosest(r.Origin.x, r.Origin.y, r.Origin.z, r.Direction.x, r.Direction.y, r.Direction.z, r.MaxDistance, out double t);
            Results[index] = new BvhHit { Index = hit, Distance = t };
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
        public NativeDynamicSphereTree Tree;
        [ReadOnly] public NativeArray<Sphere4> Primitives;
        /// <summary>One per sphere.</summary>
        [ReadOnly] public NativeArray<int> UserData;
        /// <summary>One per sphere.</summary>
        [WriteOnly] public NativeArray<int> Ids;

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
        public NativeDynamicSphereTree Tree;
        [ReadOnly] public NativeArray<int> Ids;
        /// <summary>One per id.</summary>
        [ReadOnly] public NativeArray<Sphere4> Primitives;

        public void Execute()
        {
            for (int i = 0; i < Ids.Length; i++) Tree.MoveProxy(Ids[i], Primitives[i]);
        }
    }

    /// <summary>Destroys the proxies in <see cref="Ids"/>, in order.</summary>
    [BurstCompile(FloatMode = FloatMode.Strict)]
    public struct DynamicSphereTreeDestroyJob : IJob
    {
        public NativeDynamicSphereTree Tree;
        [ReadOnly] public NativeArray<int> Ids;

        public void Execute()
        {
            for (int i = 0; i < Ids.Length; i++) Tree.DestroyProxy(Ids[i]);
        }
    }
}
