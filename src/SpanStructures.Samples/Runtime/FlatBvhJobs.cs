using System;
using SpanStructures;
using Unity.Burst;
using Unity.Collections;
using Unity.Jobs;

namespace BurstSmokeTest
{
    // Burst does not allow Span<T> in job fields or entry-point parameters, so the jobs hold NativeArrays and
    // create spans inside Execute only. FloatMode.Strict keeps Burst's double arithmetic identical to the managed
    // build, so the test can compare trees exactly. CompileSynchronously makes the first run use Burst code
    // instead of the managed fallback that runs while the Editor compiles in the background.

    /// <summary>
    /// Builds a FlatBvh over <see cref="Input"/>. Allocate <see cref="Nodes"/> with FlatBvh.MaxNodes(Input.Length)
    /// elements and <see cref="Prims"/>, <see cref="LeafToInput"/> and <see cref="InputToLeaf"/> with Input.Length.
    /// </summary>
    [BurstCompile(CompileSynchronously = true, FloatMode = FloatMode.Strict)]
    public struct BuildFlatBvhJob : IJob
    {
        [ReadOnly] public NativeArray<Sphere4> Input;
        public NativeArray<FlatBvhNode> Nodes;
        public NativeArray<Sphere4> Prims;
        public NativeArray<int> LeafToInput;
        public NativeArray<int> InputToLeaf;
        /// <summary>Node count returned by FlatBvh.Build. Every later call must slice Nodes to it.</summary>
        public NativeReference<int> NodeCount;
        /// <summary>True if Execute ran as Burst code, false if it ran as managed code.</summary>
        public NativeReference<bool> RanInBurst;

        public void Execute()
        {
            NodeCount.Value = FlatBvh.Build(Input.AsReadOnlySpan(), Nodes.AsSpan(), Prims.AsSpan(), LeafToInput.AsSpan(), InputToLeaf.AsSpan());
            RanInBurst.Value = BurstProbe.IsBurst();
        }
    }

    /// <summary>
    /// Runs FlatBvh.QuerySphere for every element of <see cref="Queries"/>. The input indices hit by query q are
    /// Hits[HitStart[q]] to Hits[HitStart[q + 1] - 1]. Allocate <see cref="HitStart"/> with Queries.Length + 1 elements.
    /// </summary>
    [BurstCompile(CompileSynchronously = true, FloatMode = FloatMode.Strict)]
    public struct QuerySphereJob : IJob
    {
        [ReadOnly] public NativeArray<FlatBvhNode> Nodes;
        [ReadOnly] public NativeArray<Sphere4> Prims;
        [ReadOnly] public NativeArray<int> LeafToInput;
        [ReadOnly] public NativeReference<int> NodeCount;
        [ReadOnly] public NativeArray<Sphere4> Queries;
        public NativeList<int> Hits;
        public NativeArray<int> HitStart;
        /// <summary>True if Execute ran as Burst code, false if it ran as managed code.</summary>
        public NativeReference<bool> RanInBurst;

        public void Execute()
        {
            // Never pass the whole MaxNodes buffer: nodes past the built count are uninitialized.
            ReadOnlySpan<FlatBvhNode> nodes = Nodes.AsReadOnlySpan().Slice(0, NodeCount.Value);
            ReadOnlySpan<Sphere4> prims = Prims.AsReadOnlySpan();
            ReadOnlySpan<int> leafToInput = LeafToInput.AsReadOnlySpan();
            var visitor = new NativeListVisitor { Hits = Hits };
            for (int q = 0; q < Queries.Length; q++)
            {
                HitStart[q] = Hits.Length;
                Sphere4 s = Queries[q];
                FlatBvh.QuerySphere(nodes, prims, leafToInput, s.X, s.Y, s.Z, s.R, ref visitor);
            }
            HitStart[Queries.Length] = Hits.Length;
            RanInBurst.Value = BurstProbe.IsBurst();
        }
    }

    /// <summary>Appends every hit to a NativeList.</summary>
    public struct NativeListVisitor : IHitVisitor
    {
        public NativeList<int> Hits;

        public bool Hit(int index)
        {
            Hits.Add(index);
            return true;
        }
    }

    internal static class BurstProbe
    {
        /// <summary>True when called from Burst code: Burst removes the [BurstDiscard] call.</summary>
        public static bool IsBurst()
        {
            bool managed = false;
            MarkManaged(ref managed);
            return !managed;
        }

        [BurstDiscard]
        private static void MarkManaged(ref bool managed) => managed = true;
    }
}
