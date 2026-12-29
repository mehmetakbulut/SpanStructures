using System;

namespace SpanStructures
{
    /// <summary>
    /// Managed owner of a <see cref="DynamicTree{T, TOps}"/> backed by arrays. Grows storage on demand.
    /// Unity code can own the same data in NativeLists instead and call <see cref="DynamicTree{T, TOps}"/> directly.
    /// Throws <see cref="ArgumentException"/> for ids that are not live proxies.
    /// </summary>
    public class DynamicPrimitiveTree<T, TOps> where T : unmanaged where TOps : struct, IPrimitiveOps<T>
    {
        private TOps _ops;
        private DynamicTreeState _state;
        private DynamicTreeNode[] _nodes;
        private T[] _prims;

        /// <summary>Creates an empty tree.</summary>
        /// <param name="capacity">Number of nodes to allocate up front (at least 4); a proxy needs about two.</param>
        /// <param name="marginAbsolute">Fat-box margin; <see cref="IPrimitiveOps{T}.FatBounds"/> defines how it applies.</param>
        /// <param name="marginRelative">Fat-box margin relative to the primitive's size.</param>
        /// <param name="ops">The primitive geometry, with any context it needs.</param>
        public DynamicPrimitiveTree(int capacity = 64, double marginAbsolute = 0, double marginRelative = 0, TOps ops = default)
        {
            _ops = ops;
            capacity = System.Math.Max(capacity, 4);
            _nodes = new DynamicTreeNode[capacity];
            _prims = new T[capacity];
            DynamicTree.Initialize(ref _state, _nodes, marginAbsolute, marginRelative);
        }

        /// <summary>The primitive geometry; holds any context the ops need.</summary>
        public ref TOps Ops => ref _ops;

        /// <summary>Number of live proxies.</summary>
        public int ProxyCount => _state.ProxyCount;
        /// <summary>Nodes in use: the proxies and the interior nodes above them.</summary>
        public int NodeCount => _state.NodeCount;
        /// <summary>Allocated nodes, used and free.</summary>
        public int Capacity => _state.Capacity;
        /// <summary>Height of the root: 0 if the tree is empty or holds one proxy.</summary>
        public int Height => _state.Root == DynamicTree.Null ? 0 : _nodes[_state.Root].Height;
        /// <summary>Number of <see cref="MoveProxy"/> calls that reinserted the proxy.</summary>
        public int Reinserts { get; private set; }

        /// <summary>Copy of the tree's header.</summary>
        public DynamicTreeState State => _state;
        /// <summary>All allocated nodes, including free ones (Height -1).</summary>
        public ReadOnlySpan<DynamicTreeNode> Nodes => _nodes;
        /// <summary>Exact primitives indexed by proxy id; entries of free nodes are stale.</summary>
        public ReadOnlySpan<T> Primitives => _prims;

        /// <summary>
        /// Grows the storage, if needed, so that <paramref name="n"/> more proxies fit without growing again.
        /// Throws <see cref="ArgumentOutOfRangeException"/> if that takes more than int.MaxValue nodes.
        /// </summary>
        public void Reserve(int n)
        {
            if (!DynamicTree.NeedsCapacity(_state, n)) return;
            long required = _state.NodeCount + 2L * n;
            if (required > int.MaxValue) throw new ArgumentOutOfRangeException(nameof(n), "The tree cannot hold more than int.MaxValue nodes.");
            long grown = _nodes.Length;
            while (grown < required) grown *= 2;
            int c = grown > int.MaxValue ? int.MaxValue : (int)grown;
            Array.Resize(ref _nodes, c);
            Array.Resize(ref _prims, c);
            DynamicTree.Grow(ref _state, _nodes);
        }

        /// <summary>Inserts a proxy and returns its id.</summary>
        public int CreateProxy(in T primitive, int userData)
        {
            Reserve(1);
            return DynamicTree<T, TOps>.CreateProxy(ref _state, _nodes, _prims, primitive, userData, ref _ops);
        }

        /// <summary>True if <paramref name="id"/> is a live proxy.</summary>
        public bool IsProxy(int id) => DynamicTree.IsProxy(_state, _nodes, id);

        /// <summary>Removes proxy <paramref name="id"/>.</summary>
        public void DestroyProxy(int id)
        {
            CheckProxy(id);
            DynamicTree.DestroyProxy(ref _state, _nodes, id);
        }

        /// <summary>Updates the exact primitive; reinserts only if it left its fat box. Returns true if it reinserted.</summary>
        public bool MoveProxy(int id, in T primitive)
        {
            CheckProxy(id);
            bool moved = DynamicTree<T, TOps>.MoveProxy(ref _state, _nodes, _prims, id, primitive, ref _ops);
            if (moved) Reinserts++;
            return moved;
        }

        /// <summary>User data of proxy <paramref name="id"/>.</summary>
        public int GetUserData(int id)
        {
            CheckProxy(id);
            return DynamicTree.GetUserData(_nodes, id);
        }

        private void CheckProxy(int id)
        {
            if (!DynamicTree.IsProxy(_state, _nodes, id)) throw new ArgumentException($"{id} is not a live proxy", nameof(id));
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.QuerySphere"/>
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            DynamicTree<T, TOps>.QuerySphere(_state, _nodes, _prims, x, y, z, r, ref _ops, ref visitor);

        /// <inheritdoc cref="DynamicTree{T, TOps}.QueryPoint"/>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            DynamicTree<T, TOps>.QueryPoint(_state, _nodes, _prims, x, y, z, ref _ops, ref visitor);

        /// <inheritdoc cref="DynamicTree{T, TOps}.Query"/>
        public void Query<TQ, TV>(ref TQ volume, ref TV visitor) where TQ : struct, IVolumeQuery<T> where TV : struct, IHitVisitor =>
            DynamicTree<T, TOps>.Query(_state, _nodes, _prims, ref volume, ref visitor);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT) =>
            DynamicTree<T, TOps>.RayCastClosest(_state, _nodes, _prims, ray, maxT, ref _ops, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            RayCastClosest(new RayQuery(ox, oy, oz, dx, dy, dz), maxT, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF, out double)"/>
        public int RayCastClosest<TF>(in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter =>
            DynamicTree<T, TOps>.RayCastClosest(_state, _nodes, _prims, ray, maxT, ref _ops, ref filter, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(in RayQuery ray, double maxT) =>
            DynamicTree<T, TOps>.RayCastAny(_state, _nodes, _prims, ray, maxT, ref _ops);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) =>
            RayCastAny(new RayQuery(ox, oy, oz, dx, dy, dz), maxT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF)"/>
        public bool RayCastAny<TF>(in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter =>
            DynamicTree<T, TOps>.RayCastAny(_state, _nodes, _prims, ray, maxT, ref _ops, ref filter);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastClosest{TQ}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double, out double)"/>
        public int CastClosest<TQ>(ref TQ cast, double maxT, out double hitT) where TQ : struct, ICastQuery<T> =>
            DynamicTree<T, TOps>.CastClosest(_state, _nodes, _prims, ref cast, maxT, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastClosest{TQ, TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double, ref TF, out double)"/>
        public int CastClosest<TQ, TF>(ref TQ cast, double maxT, ref TF filter, out double hitT)
            where TQ : struct, ICastQuery<T> where TF : struct, IRayFilter =>
            DynamicTree<T, TOps>.CastClosest(_state, _nodes, _prims, ref cast, maxT, ref filter, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastAny{TQ}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double)"/>
        public bool CastAny<TQ>(ref TQ cast, double maxT) where TQ : struct, ICastQuery<T> =>
            DynamicTree<T, TOps>.CastAny(_state, _nodes, _prims, ref cast, maxT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastAny{TQ, TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double, ref TF)"/>
        public bool CastAny<TQ, TF>(ref TQ cast, double maxT, ref TF filter)
            where TQ : struct, ICastQuery<T> where TF : struct, IRayFilter =>
            DynamicTree<T, TOps>.CastAny(_state, _nodes, _prims, ref cast, maxT, ref filter);

        /// <summary>Returns the number of leaves, or -1 if the structure is inconsistent.</summary>
        public int Validate() => DynamicTree.Validate(_state, _nodes);
    }
}
