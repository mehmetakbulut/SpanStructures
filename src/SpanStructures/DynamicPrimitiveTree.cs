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

        public int ProxyCount => _state.ProxyCount;
        public int NodeCount => _state.NodeCount;
        /// <summary>Allocated nodes, used and free.</summary>
        public int Capacity => _state.Capacity;
        public int Height => _state.Root == DynamicTree.Null ? 0 : _nodes[_state.Root].Height;
        /// <summary>Number of <see cref="MoveProxy"/> calls that reinserted the proxy.</summary>
        public int Reinserts { get; private set; }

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

        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            DynamicTree<T, TOps>.QuerySphere(_state, _nodes, _prims, x, y, z, r, ref _ops, ref visitor);

        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            DynamicTree<T, TOps>.QueryPoint(_state, _nodes, _prims, x, y, z, ref _ops, ref visitor);

        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT) =>
            DynamicTree<T, TOps>.RayCastClosest(_state, _nodes, _prims, ray, maxT, ref _ops, out hitT);

        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            RayCastClosest(new RayQuery(ox, oy, oz, dx, dy, dz), maxT, out hitT);

        /// <summary>Returns the number of leaves, or -1 if the structure is inconsistent.</summary>
        public int Validate() => DynamicTree.Validate(_state, _nodes);
    }
}
