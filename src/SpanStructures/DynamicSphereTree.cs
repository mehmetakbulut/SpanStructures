using System;

namespace SpanStructures
{
    /// <summary>
    /// Managed owner of a <see cref="DynamicTree"/> backed by arrays. Grows storage on demand.
    /// Unity code can own the same data in NativeLists instead and call <see cref="DynamicTree"/> directly.
    /// Throws <see cref="ArgumentException"/> for ids that are not live proxies.
    /// </summary>
    public sealed class DynamicSphereTree
    {
        private DynamicTreeState _state;
        private DynamicTreeNode[] _nodes;
        private Sphere4[] _spheres;

        public DynamicSphereTree(int capacity = 64, double marginAbsolute = 0, double marginRelative = 0)
        {
            capacity = System.Math.Max(capacity, 4);
            _nodes = new DynamicTreeNode[capacity];
            _spheres = new Sphere4[capacity];
            DynamicTree.Initialize(ref _state, _nodes, marginAbsolute, marginRelative);
        }

        public int ProxyCount => _state.ProxyCount;
        public int NodeCount => _state.NodeCount;
        public int Height => _state.Root == DynamicTree.Null ? 0 : _nodes[_state.Root].Height;
        public int Reinserts { get; private set; }

        public int CreateProxy(in Sphere4 sphere, int userData)
        {
            if (DynamicTree.NeedsCapacity(_state))
            {
                int c = _nodes.Length * 2;
                Array.Resize(ref _nodes, c);
                Array.Resize(ref _spheres, c);
                DynamicTree.Grow(ref _state, _nodes);
            }
            return DynamicTree.CreateProxy(ref _state, _nodes, _spheres, sphere, userData);
        }

        public void DestroyProxy(int id)
        {
            CheckProxy(id);
            DynamicTree.DestroyProxy(ref _state, _nodes, id);
        }

        public bool MoveProxy(int id, in Sphere4 sphere)
        {
            CheckProxy(id);
            bool moved = DynamicTree.MoveProxy(ref _state, _nodes, _spheres, id, sphere);
            if (moved) Reinserts++;
            return moved;
        }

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
            DynamicTree.QuerySphere(_state, _nodes, _spheres, x, y, z, r, ref visitor);

        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            DynamicTree.QueryPoint(_state, _nodes, _spheres, x, y, z, ref visitor);

        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            DynamicTree.RayCastClosest(_state, _nodes, _spheres, ox, oy, oz, dx, dy, dz, maxT, out hitT);

        /// <summary>Returns the number of leaves, or -1 if the structure is inconsistent.</summary>
        public int Validate() => DynamicTree.Validate(_state, _nodes);
    }
}
