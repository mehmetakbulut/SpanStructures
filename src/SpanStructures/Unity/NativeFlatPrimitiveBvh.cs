using System;
using System.Diagnostics;
using Unity.Collections;
using Unity.Jobs;

namespace SpanStructures
{
    /// <summary>
    /// Native owner of a <see cref="FlatBvh{T, TOps}"/>: the Unity counterpart of <see cref="FlatPrimitiveBvh{T, TOps}"/>.
    /// Every method runs on the main thread and inside Burst jobs. The lists keep their length in native memory, so a
    /// tree built by one job is complete for the jobs that depend on it, and <see cref="Nodes"/> always holds exactly
    /// the built nodes.
    /// <para>
    /// Pass the tree to a job as a field: with <c>[ReadOnly]</c> for queries, so several query jobs can run at once,
    /// and without it for <see cref="Build(ReadOnlySpan{T})"/>, <see cref="Update(ReadOnlySpan{T}, double)"/>,
    /// <see cref="Set"/> and the refit methods.
    /// </para>
    /// <para>
    /// The ops value lives in this struct, not in native memory: give it to the constructor, or set <see cref="Ops"/>
    /// before copying the tree into jobs. Native containers inside it, such as a vertex buffer, are checked by the job
    /// system like the tree's own lists, and the tree does not dispose them.
    /// </para>
    /// </summary>
    public struct NativeFlatPrimitiveBvh<T, TOps> : INativeDisposable where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        private NativeList<FlatBvhNode> m_Nodes;
        private NativeList<T> m_Prims;
        private NativeList<int> m_LeafToInput;
        private NativeList<int> m_InputToLeaf;
        private NativeReference<int> m_Rebuilds;
        private TOps m_Ops;
        private readonly int m_LeafSize;

        /// <param name="initialCapacity">Number of primitives to reserve storage for; the lists grow on demand.</param>
        /// <param name="allocator">Allocator of the lists and the build counter.</param>
        /// <param name="leafSize">Maximum number of primitives per leaf.</param>
        /// <param name="ops">The primitive geometry, with any context it needs.</param>
        public NativeFlatPrimitiveBvh(int initialCapacity, AllocatorManager.AllocatorHandle allocator, int leafSize = FlatBvh.DefaultLeafSize, TOps ops = default)
        {
            if (initialCapacity < 1) initialCapacity = 1;
            if (initialCapacity > FlatBvh.MaxCount) initialCapacity = FlatBvh.MaxCount;
            m_Nodes = new NativeList<FlatBvhNode>(FlatBvh.MaxNodes(initialCapacity), allocator);
            m_Prims = new NativeList<T>(initialCapacity, allocator);
            m_LeafToInput = new NativeList<int>(initialCapacity, allocator);
            m_InputToLeaf = new NativeList<int>(initialCapacity, allocator);
            m_Rebuilds = new NativeReference<int>(allocator);
            m_Ops = ops;
            m_LeafSize = leafSize < 1 ? 1 : leafSize;
        }

        /// <summary>True from construction until the tree is disposed.</summary>
        public bool IsCreated => m_Nodes.IsCreated;
        /// <summary>Maximum number of primitives per leaf.</summary>
        public int LeafSize => m_LeafSize;
        /// <summary>Number of primitives the tree was built over.</summary>
        public int Count => m_Prims.Length;
        /// <summary>Number of built nodes.</summary>
        public int NodeCount => m_Nodes.Length;
        /// <summary>Number of builds so far, including those by <see cref="Update(ReadOnlySpan{T}, double)"/> and <see cref="RefitOrRebuild"/>.</summary>
        public int Rebuilds => m_Rebuilds.Value;
        /// <summary>The primitive geometry. A copy of the tree made before setting it keeps the old value.</summary>
        public TOps Ops
        {
            get => m_Ops;
            set => m_Ops = value;
        }

        /// <summary>The built nodes in depth-first order.</summary>
        public NativeArray<FlatBvhNode>.ReadOnly Nodes => m_Nodes.AsArray().AsReadOnly();
        /// <summary>The primitives in leaf order.</summary>
        public NativeArray<T>.ReadOnly Primitives => m_Prims.AsArray().AsReadOnly();
        /// <summary>Input index of each primitive in leaf order.</summary>
        public NativeArray<int>.ReadOnly LeafToInput => m_LeafToInput.AsArray().AsReadOnly();
        /// <summary>Position in leaf order of each input element.</summary>
        public NativeArray<int>.ReadOnly InputToLeaf => m_InputToLeaf.AsArray().AsReadOnly();

        private ReadOnlySpan<FlatBvhNode> NodeSpan => m_Nodes.AsArray().AsReadOnlySpan();
        private ReadOnlySpan<T> PrimSpan => m_Prims.AsArray().AsReadOnlySpan();
        private ReadOnlySpan<int> LeafToInputSpan => m_LeafToInput.AsArray().AsReadOnlySpan();

        /// <summary>
        /// Builds the tree over <paramref name="input"/>; queries then report indices into it.
        /// <paramref name="input"/> must not be memory of this tree, such as <see cref="Primitives"/>.
        /// If it is longer than <see cref="FlatBvh.MaxCount"/>, throws while Unity's collection checks are on and leaves
        /// the tree empty while they are off.
        /// </summary>
        public void Build(ReadOnlySpan<T> input)
        {
            int n = input.Length;
            CheckCount(n);
            if (n > FlatBvh.MaxCount) n = 0;
            input = input.Slice(0, n);
            m_Nodes.ResizeUninitialized(FlatBvh.MaxNodes(n));
            m_Prims.ResizeUninitialized(n);
            m_LeafToInput.ResizeUninitialized(n);
            m_InputToLeaf.ResizeUninitialized(n);
            int nodeCount = FlatBvh<T, TOps>.Build(input, m_Nodes.AsArray().AsSpan(), m_Prims.AsArray().AsSpan(),
                                                   m_LeafToInput.AsArray().AsSpan(), m_InputToLeaf.AsArray().AsSpan(), ref m_Ops, m_LeafSize);
            m_Nodes.ResizeUninitialized(nodeCount);
            m_Rebuilds.Value++;
        }

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private static void CheckCount(int count)
        {
            if (count > FlatBvh.MaxCount)
                throw new ArgumentException("Input is longer than FlatBvh.MaxCount.");
        }

        /// <inheritdoc cref="Build(ReadOnlySpan{T})"/>
        public void Build(NativeArray<T> input) => Build(input.AsReadOnlySpan());

        /// <summary>
        /// Takes new primitives for the same input and keeps the tree usable: refits, and rebuilds if
        /// <see cref="FlatBvh.Degradation"/> exceeds <paramref name="rebuildThreshold"/> or the input length changed.
        /// Returns true if it rebuilt. Gives the same tree as <see cref="FlatPrimitiveBvh{T, TOps}.Set"/> for every
        /// element followed by <see cref="FlatPrimitiveBvh{T, TOps}.RefitOrRebuild"/>.
        /// <paramref name="input"/> must not be memory of this tree, such as <see cref="Primitives"/>.
        /// </summary>
        public bool Update(ReadOnlySpan<T> input, double rebuildThreshold = FlatBvh.DefaultRebuildThreshold)
        {
            int n = input.Length;
            if (n != Count)
            {
                Build(input);
                return true;
            }
            Span<T> prims = m_Prims.AsArray().AsSpan();
            ReadOnlySpan<int> inputToLeaf = m_InputToLeaf.AsArray().AsReadOnlySpan();
            for (int i = 0; i < n; i++) prims[inputToLeaf[i]] = input[i];
            Span<FlatBvhNode> nodes = m_Nodes.AsArray().AsSpan();
            FlatBvh<T, TOps>.Refit(nodes, prims, ref m_Ops);
            if (n == 0 || FlatBvh.Degradation(nodes) <= rebuildThreshold) return false;
            Build(input);
            return true;
        }

        /// <inheritdoc cref="Update(ReadOnlySpan{T}, double)"/>
        public bool Update(NativeArray<T> input, double rebuildThreshold = FlatBvh.DefaultRebuildThreshold) =>
            Update(input.AsReadOnlySpan(), rebuildThreshold);

        /// <summary>Replaces the primitive of input element <paramref name="inputIndex"/>; call a refit method afterwards.</summary>
        public void Set(int inputIndex, in T primitive)
        {
            CheckInputIndex(inputIndex);
            m_Prims[m_InputToLeaf[inputIndex]] = primitive;
        }

        /// <summary>Current primitive of input element <paramref name="inputIndex"/>.</summary>
        public T Get(int inputIndex)
        {
            CheckInputIndex(inputIndex);
            return m_Prims[m_InputToLeaf[inputIndex]];
        }

        /// <summary>Recomputes every box after <see cref="Set"/>, keeping the tree's shape.</summary>
        public void Refit() => FlatBvh<T, TOps>.Refit(m_Nodes.AsArray().AsSpan(), PrimSpan, ref m_Ops);

        /// <summary>
        /// Refits, then rebuilds from the current primitives if <see cref="FlatBvh.Degradation"/> exceeds
        /// <paramref name="threshold"/>. Returns true if it rebuilt. Rebuilding allocates a temporary copy with Allocator.Temp.
        /// </summary>
        public bool RefitOrRebuild(double threshold = FlatBvh.DefaultRebuildThreshold)
        {
            Refit();
            int n = Count;
            if (n == 0 || Degradation <= threshold) return false;
            var input = new NativeArray<T>(n, Allocator.Temp, NativeArrayOptions.UninitializedMemory);
            NativeArray<T> prims = m_Prims.AsArray();
            NativeArray<int> leafToInput = m_LeafToInput.AsArray();
            for (int k = 0; k < n; k++) input[leafToInput[k]] = prims[k];
            Build(input.AsReadOnlySpan());
            input.Dispose();
            return true;
        }

        /// <summary>Current <see cref="FlatBvh.Degradation"/>; 1 right after a build.</summary>
        public double Degradation => FlatBvh.Degradation(NodeSpan);

        /// <summary>Current <see cref="FlatBvh.SahCost"/>.</summary>
        public double SahCost => FlatBvh.SahCost(NodeSpan);

        /// <inheritdoc cref="FlatBvh{T, TOps}.QuerySphere"/>
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            FlatBvh<T, TOps>.QuerySphere(NodeSpan, PrimSpan, LeafToInputSpan, x, y, z, r, ref m_Ops, ref visitor);

        /// <inheritdoc cref="FlatBvh{T, TOps}.QueryPoint"/>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            FlatBvh<T, TOps>.QueryPoint(NodeSpan, PrimSpan, LeafToInputSpan, x, y, z, ref m_Ops, ref visitor);

        /// <inheritdoc cref="FlatBvh{T, TOps}.Query"/>
        public void Query<TQ, TV>(ref TQ volume, ref TV visitor) where TQ : struct, IVolumeQuery<T> where TV : struct, IHitVisitor =>
            FlatBvh<T, TOps>.Query(NodeSpan, PrimSpan, LeafToInputSpan, ref volume, ref visitor);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT) =>
            FlatBvh<T, TOps>.RayCastClosest(NodeSpan, PrimSpan, LeafToInputSpan, ray, maxT, ref m_Ops, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            RayCastClosest(new RayQuery(ox, oy, oz, dx, dy, dz), maxT, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF, out double)"/>
        public int RayCastClosest<TF>(in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter =>
            FlatBvh<T, TOps>.RayCastClosest(NodeSpan, PrimSpan, LeafToInputSpan, ray, maxT, ref m_Ops, ref filter, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(in RayQuery ray, double maxT) =>
            FlatBvh<T, TOps>.RayCastAny(NodeSpan, PrimSpan, LeafToInputSpan, ray, maxT, ref m_Ops);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) =>
            RayCastAny(new RayQuery(ox, oy, oz, dx, dy, dz), maxT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF)"/>
        public bool RayCastAny<TF>(in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter =>
            FlatBvh<T, TOps>.RayCastAny(NodeSpan, PrimSpan, LeafToInputSpan, ray, maxT, ref m_Ops, ref filter);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastClosest{TQ}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, out double)"/>
        public int CastClosest<TQ>(ref TQ cast, double maxT, out double hitT) where TQ : struct, ICastQuery<T> =>
            FlatBvh<T, TOps>.CastClosest(NodeSpan, PrimSpan, LeafToInputSpan, ref cast, maxT, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastClosest{TQ, TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, ref TF, out double)"/>
        public int CastClosest<TQ, TF>(ref TQ cast, double maxT, ref TF filter, out double hitT)
            where TQ : struct, ICastQuery<T> where TF : struct, IRayFilter =>
            FlatBvh<T, TOps>.CastClosest(NodeSpan, PrimSpan, LeafToInputSpan, ref cast, maxT, ref filter, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastAny{TQ}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double)"/>
        public bool CastAny<TQ>(ref TQ cast, double maxT) where TQ : struct, ICastQuery<T> =>
            FlatBvh<T, TOps>.CastAny(NodeSpan, PrimSpan, LeafToInputSpan, ref cast, maxT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastAny{TQ, TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, ref TF)"/>
        public bool CastAny<TQ, TF>(ref TQ cast, double maxT, ref TF filter)
            where TQ : struct, ICastQuery<T> where TF : struct, IRayFilter =>
            FlatBvh<T, TOps>.CastAny(NodeSpan, PrimSpan, LeafToInputSpan, ref cast, maxT, ref filter);

        /// <inheritdoc cref="FlatBvh{T, TOps}.Nearest"/>
        public int Nearest(double x, double y, double z, out double distance) =>
            FlatBvh<T, TOps>.Nearest(NodeSpan, PrimSpan, LeafToInputSpan, x, y, z, ref m_Ops, out distance);

        /// <inheritdoc cref="FlatBvh{T, TOps}.ForEachOverlappingPair"/>
        public void ForEachOverlappingPair<TP>(ref TP pairs) where TP : struct, IPairVisitor =>
            FlatBvh<T, TOps>.ForEachOverlappingPair(NodeSpan, PrimSpan, LeafToInputSpan, ref m_Ops, ref pairs);

        /// <summary>Frees the lists and the build counter.</summary>
        public void Dispose()
        {
            m_Nodes.Dispose();
            m_Prims.Dispose();
            m_LeafToInput.Dispose();
            m_InputToLeaf.Dispose();
            m_Rebuilds.Dispose();
        }

        /// <summary>
        /// Schedules freeing the lists and the build counter after <paramref name="inputDeps"/> and returns the handle
        /// of that work.
        /// </summary>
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
