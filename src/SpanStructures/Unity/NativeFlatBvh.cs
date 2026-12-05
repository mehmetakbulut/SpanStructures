using System;
using System.Diagnostics;
using Unity.Collections;
using Unity.Jobs;

namespace SpanStructures
{
    /// <summary>
    /// Native owner of a <see cref="FlatBvh"/>: the Unity counterpart of <see cref="FlatSphereBvh"/>. Every method
    /// runs on the main thread and inside Burst jobs. The lists keep their length in native memory, so a tree built
    /// by one job is complete for the jobs that depend on it, and <see cref="Nodes"/> always holds exactly the built
    /// nodes.
    /// <para>
    /// Pass the tree to a job as a field: with <c>[ReadOnly]</c> for queries, so several query jobs can run at once,
    /// and without it for <see cref="Build(ReadOnlySpan{Sphere4})"/>, <see cref="Update(ReadOnlySpan{Sphere4}, double)"/>,
    /// <see cref="Set"/> and the refit methods.
    /// </para>
    /// </summary>
    public struct NativeFlatBvh : INativeDisposable
    {
        private NativeList<FlatBvhNode> m_Nodes;
        private NativeList<Sphere4> m_Prims;
        private NativeList<int> m_LeafToInput;
        private NativeList<int> m_InputToLeaf;
        private NativeReference<int> m_Rebuilds;
        private readonly int m_LeafSize;

        /// <param name="initialCapacity">Number of spheres to reserve storage for; the lists grow on demand.</param>
        /// <param name="allocator">Allocator of the lists and the build counter.</param>
        /// <param name="leafSize">Maximum number of spheres per leaf.</param>
        public NativeFlatBvh(int initialCapacity, AllocatorManager.AllocatorHandle allocator, int leafSize = FlatBvh.DefaultLeafSize)
        {
            if (initialCapacity < 1) initialCapacity = 1;
            m_Nodes = new NativeList<FlatBvhNode>(FlatBvh.MaxNodes(initialCapacity), allocator);
            m_Prims = new NativeList<Sphere4>(initialCapacity, allocator);
            m_LeafToInput = new NativeList<int>(initialCapacity, allocator);
            m_InputToLeaf = new NativeList<int>(initialCapacity, allocator);
            m_Rebuilds = new NativeReference<int>(allocator);
            m_LeafSize = leafSize < 1 ? 1 : leafSize;
        }

        public bool IsCreated => m_Nodes.IsCreated;
        public int LeafSize => m_LeafSize;
        /// <summary>Number of spheres the tree was built over.</summary>
        public int Count => m_Prims.Length;
        public int NodeCount => m_Nodes.Length;
        /// <summary>Number of builds so far, including those by <see cref="Update(ReadOnlySpan{Sphere4}, double)"/> and <see cref="RefitOrRebuild"/>.</summary>
        public int Rebuilds => m_Rebuilds.Value;

        /// <summary>The built nodes in depth-first order.</summary>
        public NativeArray<FlatBvhNode>.ReadOnly Nodes => m_Nodes.AsArray().AsReadOnly();
        /// <summary>The spheres in leaf order.</summary>
        public NativeArray<Sphere4>.ReadOnly Primitives => m_Prims.AsArray().AsReadOnly();
        public NativeArray<int>.ReadOnly LeafToInput => m_LeafToInput.AsArray().AsReadOnly();
        public NativeArray<int>.ReadOnly InputToLeaf => m_InputToLeaf.AsArray().AsReadOnly();

        private ReadOnlySpan<FlatBvhNode> NodeSpan => m_Nodes.AsArray().AsReadOnlySpan();
        private ReadOnlySpan<Sphere4> PrimSpan => m_Prims.AsArray().AsReadOnlySpan();
        private ReadOnlySpan<int> LeafToInputSpan => m_LeafToInput.AsArray().AsReadOnlySpan();

        /// <summary>
        /// Builds the tree over <paramref name="input"/>; queries then report indices into it.
        /// <paramref name="input"/> must not be memory of this tree, such as <see cref="Primitives"/>.
        /// </summary>
        public void Build(ReadOnlySpan<Sphere4> input)
        {
            int n = input.Length;
            m_Nodes.ResizeUninitialized(FlatBvh.MaxNodes(n));
            m_Prims.ResizeUninitialized(n);
            m_LeafToInput.ResizeUninitialized(n);
            m_InputToLeaf.ResizeUninitialized(n);
            int nodeCount = FlatBvh.Build(input, m_Nodes.AsArray().AsSpan(), m_Prims.AsArray().AsSpan(),
                                          m_LeafToInput.AsArray().AsSpan(), m_InputToLeaf.AsArray().AsSpan(), m_LeafSize);
            m_Nodes.ResizeUninitialized(nodeCount);
            m_Rebuilds.Value++;
        }

        /// <inheritdoc cref="Build(ReadOnlySpan{Sphere4})"/>
        public void Build(NativeArray<Sphere4> input) => Build(input.AsReadOnlySpan());

        /// <summary>
        /// Takes new spheres for the same input and keeps the tree usable: refits, and rebuilds if
        /// <see cref="FlatBvh.Degradation"/> exceeds <paramref name="rebuildThreshold"/> or the input length changed.
        /// Returns true if it rebuilt. Gives the same tree as <see cref="FlatSphereBvh.Set"/> for every element followed
        /// by <see cref="FlatSphereBvh.RefitOrRebuild"/>.
        /// </summary>
        public bool Update(ReadOnlySpan<Sphere4> input, double rebuildThreshold = FlatSphereBvh.DefaultRebuildThreshold)
        {
            int n = input.Length;
            if (n != Count)
            {
                Build(input);
                return true;
            }
            Span<Sphere4> prims = m_Prims.AsArray().AsSpan();
            ReadOnlySpan<int> inputToLeaf = m_InputToLeaf.AsArray().AsReadOnlySpan();
            for (int i = 0; i < n; i++) prims[inputToLeaf[i]] = input[i];
            Span<FlatBvhNode> nodes = m_Nodes.AsArray().AsSpan();
            FlatBvh.Refit(nodes, prims);
            if (n == 0 || FlatBvh.Degradation(nodes) <= rebuildThreshold) return false;
            Build(input);
            return true;
        }

        /// <inheritdoc cref="Update(ReadOnlySpan{Sphere4}, double)"/>
        public bool Update(NativeArray<Sphere4> input, double rebuildThreshold = FlatSphereBvh.DefaultRebuildThreshold) =>
            Update(input.AsReadOnlySpan(), rebuildThreshold);

        /// <summary>Replaces the sphere of input element <paramref name="inputIndex"/>; call a refit method afterwards.</summary>
        public void Set(int inputIndex, in Sphere4 sphere)
        {
            CheckInputIndex(inputIndex);
            m_Prims[m_InputToLeaf[inputIndex]] = sphere;
        }

        /// <summary>Current sphere of input element <paramref name="inputIndex"/>.</summary>
        public Sphere4 Get(int inputIndex)
        {
            CheckInputIndex(inputIndex);
            return m_Prims[m_InputToLeaf[inputIndex]];
        }

        /// <summary>Recomputes every box after <see cref="Set"/>, keeping the tree's shape.</summary>
        public void Refit() => FlatBvh.Refit(m_Nodes.AsArray().AsSpan(), PrimSpan);

        /// <summary>
        /// Refits, then rebuilds from the current spheres if <see cref="FlatBvh.Degradation"/> exceeds
        /// <paramref name="threshold"/>. Returns true if it rebuilt. Rebuilding allocates a temporary copy with Allocator.Temp.
        /// </summary>
        public bool RefitOrRebuild(double threshold = FlatSphereBvh.DefaultRebuildThreshold)
        {
            Refit();
            int n = Count;
            if (n == 0 || Degradation() <= threshold) return false;
            var input = new NativeArray<Sphere4>(n, Allocator.Temp, NativeArrayOptions.UninitializedMemory);
            NativeArray<Sphere4> prims = m_Prims.AsArray();
            NativeArray<int> leafToInput = m_LeafToInput.AsArray();
            for (int k = 0; k < n; k++) input[leafToInput[k]] = prims[k];
            Build(input.AsReadOnlySpan());
            input.Dispose();
            return true;
        }

        /// <summary>Current <see cref="FlatBvh.Degradation"/>; 1 right after a build.</summary>
        public double Degradation() => FlatBvh.Degradation(NodeSpan);

        /// <inheritdoc cref="FlatBvh.QuerySphere"/>
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            FlatBvh.QuerySphere(NodeSpan, PrimSpan, LeafToInputSpan, x, y, z, r, ref visitor);

        /// <inheritdoc cref="FlatBvh.QueryPoint"/>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            FlatBvh.QueryPoint(NodeSpan, PrimSpan, LeafToInputSpan, x, y, z, ref visitor);

        /// <inheritdoc cref="FlatBvh.RayCastClosest"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            FlatBvh.RayCastClosest(NodeSpan, PrimSpan, LeafToInputSpan, ox, oy, oz, dx, dy, dz, maxT, out hitT);

        /// <inheritdoc cref="FlatBvh.Nearest"/>
        public int Nearest(double x, double y, double z, out double distance) =>
            FlatBvh.Nearest(NodeSpan, PrimSpan, LeafToInputSpan, x, y, z, out distance);

        /// <inheritdoc cref="FlatBvh.ForEachOverlappingPair"/>
        public void ForEachOverlappingPair<TP>(ref TP pairs) where TP : struct, IPairVisitor =>
            FlatBvh.ForEachOverlappingPair(NodeSpan, PrimSpan, LeafToInputSpan, ref pairs);

        public void Dispose()
        {
            m_Nodes.Dispose();
            m_Prims.Dispose();
            m_LeafToInput.Dispose();
            m_InputToLeaf.Dispose();
            m_Rebuilds.Dispose();
        }

        public JobHandle Dispose(JobHandle inputDeps) =>
            JobHandle.CombineDependencies(
                JobHandle.CombineDependencies(m_Nodes.Dispose(inputDeps), m_Prims.Dispose(inputDeps), m_LeafToInput.Dispose(inputDeps)),
                m_InputToLeaf.Dispose(inputDeps),
                m_Rebuilds.Dispose(inputDeps));

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private void CheckInputIndex(int inputIndex)
        {
            if ((uint)inputIndex >= (uint)m_InputToLeaf.Length)
                throw new ArgumentOutOfRangeException(nameof(inputIndex), "Input index is out of range of the built input.");
        }
    }
}
