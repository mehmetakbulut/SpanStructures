using System;
using System.Diagnostics;
using Unity.Collections;
using Unity.Jobs;

namespace SpanStructures
{
    /// <summary>
    /// Native owner of a <see cref="DynamicTree{T, TOps}"/>: the Unity counterpart of
    /// <see cref="DynamicPrimitiveTree{T, TOps}"/>, growing its storage on demand. Every method runs on the main thread
    /// and inside Burst jobs; the tree's header lives in a NativeReference, so changes made in one job are seen by the
    /// jobs that depend on it.
    /// <para>
    /// Pass the tree to a job as a field: with <c>[ReadOnly]</c> for queries, so several query jobs can run at once,
    /// and without it to create, move or destroy proxies. Proxy ids are the same as a
    /// <see cref="DynamicPrimitiveTree{T, TOps}"/> would return for the same calls. Fat boxes must
    /// not contain NaN, as for <see cref="DynamicTree{T, TOps}"/>.
    /// </para>
    /// <para>
    /// While Unity's collection checks are on, methods that take an id throw if it is not a live proxy. While they are
    /// off, DestroyProxy and MoveProxy ignore such ids and the result of GetUserData is undefined.
    /// </para>
    /// <para>
    /// The ops value lives in this struct, not in native memory: give it to the constructor, or set <see cref="Ops"/>
    /// before copying the tree into jobs. Native containers inside it are checked by the job system like the tree's own
    /// lists, and the tree does not dispose them.
    /// </para>
    /// </summary>
    public struct NativeDynamicPrimitiveTree<T, TOps> : INativeDisposable where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        private NativeList<DynamicTreeNode> m_Nodes;
        private NativeList<T> m_Prims;
        private NativeReference<DynamicTreeState> m_State;
        private NativeReference<int> m_Reinserts;
        private TOps m_Ops;

        /// <param name="capacity">Number of nodes to allocate up front (at least 4); a proxy needs about two.</param>
        /// <param name="allocator">Allocator of the node and primitive lists and the header.</param>
        /// <param name="marginAbsolute">Fat-box margin; <see cref="IPrimitiveOps{T}.FatBounds"/> defines how it applies.</param>
        /// <param name="marginRelative">Fat-box margin relative to the primitive's size.</param>
        /// <param name="ops">The primitive geometry, with any context it needs.</param>
        public NativeDynamicPrimitiveTree(int capacity, AllocatorManager.AllocatorHandle allocator, double marginAbsolute = 0, double marginRelative = 0, TOps ops = default)
        {
            if (capacity < 4) capacity = 4;
            m_Nodes = new NativeList<DynamicTreeNode>(capacity, allocator);
            m_Nodes.Resize(capacity, NativeArrayOptions.ClearMemory);
            m_Prims = new NativeList<T>(capacity, allocator);
            m_Prims.Resize(capacity, NativeArrayOptions.ClearMemory);
            m_State = new NativeReference<DynamicTreeState>(allocator);
            m_Reinserts = new NativeReference<int>(allocator);
            m_Ops = ops;
            var state = default(DynamicTreeState);
            DynamicTree.Initialize(ref state, m_Nodes.AsArray().AsSpan(), marginAbsolute, marginRelative);
            m_State.Value = state;
        }

        /// <summary>True from construction until the tree is disposed.</summary>
        public bool IsCreated => m_State.IsCreated;
        /// <summary>Number of live proxies.</summary>
        public int ProxyCount => m_State.Value.ProxyCount;
        /// <summary>Nodes in use: the proxies and the interior nodes above them.</summary>
        public int NodeCount => m_State.Value.NodeCount;
        /// <summary>Allocated nodes, used and free.</summary>
        public int Capacity => m_State.Value.Capacity;
        /// <summary>Height of the root: 0 if the tree is empty or holds one proxy.</summary>
        public int Height
        {
            get
            {
                int root = m_State.Value.Root;
                return root == DynamicTree.Null ? 0 : m_Nodes[root].Height;
            }
        }
        /// <summary>Number of <see cref="MoveProxy"/> calls that reinserted the proxy.</summary>
        public int Reinserts => m_Reinserts.Value;
        /// <summary>The primitive geometry. A copy of the tree made before setting it keeps the old value.</summary>
        public TOps Ops
        {
            get => m_Ops;
            set => m_Ops = value;
        }

        /// <summary>Copy of the tree's header.</summary>
        public DynamicTreeState State => m_State.Value;
        /// <summary>All allocated nodes, including free ones (Height -1).</summary>
        public NativeArray<DynamicTreeNode>.ReadOnly Nodes => m_Nodes.AsArray().AsReadOnly();
        /// <summary>Exact primitives indexed by proxy id; entries of free nodes are stale.</summary>
        public NativeArray<T>.ReadOnly Primitives => m_Prims.AsArray().AsReadOnly();

        private ReadOnlySpan<DynamicTreeNode> NodeSpan => m_Nodes.AsArray().AsReadOnlySpan();
        private ReadOnlySpan<T> PrimSpan => m_Prims.AsArray().AsReadOnlySpan();

        /// <summary>
        /// Grows the storage, if needed, so that <paramref name="n"/> more proxies fit without growing again.
        /// If that takes more than int.MaxValue nodes, throws while Unity's collection checks are on and does nothing
        /// while they are off.
        /// </summary>
        public void Reserve(int n)
        {
            DynamicTreeState s = m_State.Value;
            if (!DynamicTree.NeedsCapacity(s, n)) return;
            long required = s.NodeCount + 2L * n;
            CheckReserve(required);
            if (required > int.MaxValue) return;
            long grown = m_Nodes.Length;
            while (grown < required) grown *= 2;
            int capacity = grown > int.MaxValue ? int.MaxValue : (int)grown;
            m_Nodes.Resize(capacity, NativeArrayOptions.ClearMemory);
            m_Prims.Resize(capacity, NativeArrayOptions.ClearMemory);
            DynamicTree.Grow(ref s, m_Nodes.AsArray().AsSpan());
            m_State.Value = s;
        }

        /// <summary>
        /// Inserts a proxy and returns its id. If the tree cannot grow, throws while Unity's collection checks are on and
        /// returns <see cref="DynamicTree.Null"/> while they are off.
        /// </summary>
        public int CreateProxy(in T primitive, int userData)
        {
            Reserve(1);
            DynamicTreeState s = m_State.Value;
            int id = DynamicTree<T, TOps>.CreateProxy(ref s, m_Nodes.AsArray().AsSpan(), m_Prims.AsArray().AsSpan(), primitive, userData, ref m_Ops);
            m_State.Value = s;
            return id;
        }

        /// <summary>Removes proxy <paramref name="id"/>.</summary>
        public void DestroyProxy(int id)
        {
            CheckProxy(id);
            DynamicTreeState s = m_State.Value;
            DynamicTree.DestroyProxy(ref s, m_Nodes.AsArray().AsSpan(), id);
            m_State.Value = s;
        }

        /// <summary>Updates the exact primitive; reinserts only if it left its fat box. Returns true if it reinserted.</summary>
        public bool MoveProxy(int id, in T primitive)
        {
            CheckProxy(id);
            DynamicTreeState s = m_State.Value;
            bool moved = DynamicTree<T, TOps>.MoveProxy(ref s, m_Nodes.AsArray().AsSpan(), m_Prims.AsArray().AsSpan(), id, primitive, ref m_Ops);
            m_State.Value = s;
            if (moved) m_Reinserts.Value++;
            return moved;
        }

        /// <summary>User data of proxy <paramref name="id"/>.</summary>
        public int GetUserData(int id)
        {
            CheckProxy(id);
            return DynamicTree.GetUserData(NodeSpan, id);
        }

        /// <summary>True if <paramref name="id"/> is a live proxy.</summary>
        public bool IsProxy(int id) => DynamicTree.IsProxy(m_State.Value, NodeSpan, id);

        /// <inheritdoc cref="DynamicTree{T, TOps}.QuerySphere"/>
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            DynamicTree<T, TOps>.QuerySphere(m_State.Value, NodeSpan, PrimSpan, x, y, z, r, ref m_Ops, ref visitor);

        /// <inheritdoc cref="DynamicTree{T, TOps}.QueryPoint"/>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            DynamicTree<T, TOps>.QueryPoint(m_State.Value, NodeSpan, PrimSpan, x, y, z, ref m_Ops, ref visitor);

        /// <inheritdoc cref="DynamicTree{T, TOps}.Query"/>
        public void Query<TQ, TV>(ref TQ volume, ref TV visitor) where TQ : struct, IVolumeQuery<T> where TV : struct, IHitVisitor =>
            DynamicTree<T, TOps>.Query(m_State.Value, NodeSpan, PrimSpan, ref volume, ref visitor);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT) =>
            DynamicTree<T, TOps>.RayCastClosest(m_State.Value, NodeSpan, PrimSpan, ray, maxT, ref m_Ops, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            RayCastClosest(new RayQuery(ox, oy, oz, dx, dy, dz), maxT, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF, out double)"/>
        public int RayCastClosest<TF>(in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter =>
            DynamicTree<T, TOps>.RayCastClosest(m_State.Value, NodeSpan, PrimSpan, ray, maxT, ref m_Ops, ref filter, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(in RayQuery ray, double maxT) =>
            DynamicTree<T, TOps>.RayCastAny(m_State.Value, NodeSpan, PrimSpan, ray, maxT, ref m_Ops);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) =>
            RayCastAny(new RayQuery(ox, oy, oz, dx, dy, dz), maxT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF)"/>
        public bool RayCastAny<TF>(in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter =>
            DynamicTree<T, TOps>.RayCastAny(m_State.Value, NodeSpan, PrimSpan, ray, maxT, ref m_Ops, ref filter);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastClosest{TQ}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double, out double)"/>
        public int CastClosest<TQ>(ref TQ cast, double maxT, out double hitT) where TQ : struct, ICastQuery<T> =>
            DynamicTree<T, TOps>.CastClosest(m_State.Value, NodeSpan, PrimSpan, ref cast, maxT, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastClosest{TQ, TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double, ref TF, out double)"/>
        public int CastClosest<TQ, TF>(ref TQ cast, double maxT, ref TF filter, out double hitT)
            where TQ : struct, ICastQuery<T> where TF : struct, IRayFilter =>
            DynamicTree<T, TOps>.CastClosest(m_State.Value, NodeSpan, PrimSpan, ref cast, maxT, ref filter, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastAny{TQ}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double)"/>
        public bool CastAny<TQ>(ref TQ cast, double maxT) where TQ : struct, ICastQuery<T> =>
            DynamicTree<T, TOps>.CastAny(m_State.Value, NodeSpan, PrimSpan, ref cast, maxT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastAny{TQ, TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double, ref TF)"/>
        public bool CastAny<TQ, TF>(ref TQ cast, double maxT, ref TF filter)
            where TQ : struct, ICastQuery<T> where TF : struct, IRayFilter =>
            DynamicTree<T, TOps>.CastAny(m_State.Value, NodeSpan, PrimSpan, ref cast, maxT, ref filter);

        /// <summary>Returns the number of leaves, or -1 if the structure is inconsistent.</summary>
        public int Validate() => DynamicTree.Validate(m_State.Value, NodeSpan);

        /// <summary>Frees the node and primitive lists, the header and the reinsert counter.</summary>
        public void Dispose()
        {
            m_Nodes.Dispose();
            m_Prims.Dispose();
            m_State.Dispose();
            m_Reinserts.Dispose();
        }

        /// <summary>
        /// Schedules freeing the node and primitive lists, the header and the reinsert counter after
        /// <paramref name="inputDeps"/> and returns the handle of that work.
        /// </summary>
        public JobHandle Dispose(JobHandle inputDeps) =>
            JobHandle.CombineDependencies(
                JobHandle.CombineDependencies(m_Nodes.Dispose(inputDeps), m_Prims.Dispose(inputDeps), m_State.Dispose(inputDeps)),
                m_Reinserts.Dispose(inputDeps));

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private static void CheckReserve(long nodes)
        {
            if (nodes > int.MaxValue)
                throw new ArgumentOutOfRangeException("n", "The tree cannot hold more than int.MaxValue nodes.");
        }

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private void CheckProxy(int id)
        {
            if (!DynamicTree.IsProxy(m_State.Value, NodeSpan, id))
                throw new ArgumentException("Id is not a live proxy.", nameof(id));
        }
    }
}
