using System;

namespace SpanStructures
{
    /// <summary>
    /// A dynamic tree over spheres, boxes, capsules, triangles and oriented boxes in any mix. Each type keeps its own packed
    /// array and the tree refers to a primitive by type and position, so a primitive takes the memory of its own type. Grows
    /// storage on demand. Queries report the proxies' user data, as <see cref="DynamicPrimitiveTree{T, TOps}"/> does.
    /// <para>
    /// Queries treat each primitive as a tree of its own type would. Pairs of different types overlap when they enter
    /// each other: spheres, capsules and both kinds of box are solid, a triangle has no interior, and two triangles never
    /// overlap. Touching is no overlap. An invalid primitive, such as a sphere with a NaN radius, matches nothing; use one
    /// for an unused element, so the others keep their indices.
    /// </para>
    /// Throws <see cref="ArgumentException"/> for ids that are not live proxies.
    /// </summary>
    public class DynamicMixedTree
    {
        /// <summary>The primitives of one type, without gaps, and the proxy of each.</summary>
        private struct Column<T>
        {
            public T[] Items;
            public int[] Proxies;
            public int Count;
        }

        private DynamicTreeState _state;
        private DynamicTreeNode[] _nodes;
        private PrimitiveId[] _refs;
        private Column<Sphere4> _spheres = NewColumn<Sphere4>();
        private Column<Aabb> _boxes = NewColumn<Aabb>();
        private Column<Capsule> _capsules = NewColumn<Capsule>();
        private Column<Triangle> _triangles = NewColumn<Triangle>();
        private Column<Obb> _obbs = NewColumn<Obb>();

        private static Column<T> NewColumn<T>() => new Column<T> { Items = Array.Empty<T>(), Proxies = Array.Empty<int>() };

        /// <summary>Creates an empty tree.</summary>
        /// <param name="capacity">Number of nodes to allocate up front (at least 4); a proxy needs about two.</param>
        /// <param name="marginAbsolute">Fat-box margin; <see cref="IPrimitiveOps{T}.FatBounds"/> of each type defines how it applies.</param>
        /// <param name="marginRelative">Fat-box margin relative to the primitive's size.</param>
        public DynamicMixedTree(int capacity = 64, double marginAbsolute = 0, double marginRelative = 0)
        {
            capacity = System.Math.Max(capacity, 4);
            _nodes = new DynamicTreeNode[capacity];
            _refs = new PrimitiveId[capacity];
            DynamicTree.Initialize(ref _state, _nodes, marginAbsolute, marginRelative);
        }

        /// <summary>Number of live proxies.</summary>
        public int ProxyCount => _state.ProxyCount;
        /// <summary>Nodes in use: the proxies and the interior nodes above them.</summary>
        public int NodeCount => _state.NodeCount;
        /// <summary>Allocated nodes, used and free.</summary>
        public int Capacity => _state.Capacity;
        /// <summary>Height of the root: 0 if the tree is empty or holds one proxy.</summary>
        public int Height => _state.Root == DynamicTree.Null ? 0 : _nodes[_state.Root].Height;
        /// <summary>Number of <c>MoveProxy</c> calls that reinserted the proxy.</summary>
        public int Reinserts { get; private set; }

        /// <summary>Copy of the tree's header.</summary>
        public DynamicTreeState State => _state;
        /// <summary>All allocated nodes, including free ones (Height -1).</summary>
        public ReadOnlySpan<DynamicTreeNode> Nodes => _nodes;

        private MixedOps<ArrayMixedStore> MixedOps => new MixedOps<ArrayMixedStore>
        {
            Store = new ArrayMixedStore
            {
                Spheres = _spheres.Items, Boxes = _boxes.Items, Capsules = _capsules.Items, Triangles = _triangles.Items, Obbs = _obbs.Items
            }
        };

        /// <summary>Number of live proxies of one type.</summary>
        public int CountOf(PrimitiveType type)
        {
            switch (type)
            {
                case PrimitiveType.Sphere: return _spheres.Count;
                case PrimitiveType.Aabb: return _boxes.Count;
                case PrimitiveType.Capsule: return _capsules.Count;
                case PrimitiveType.Triangle: return _triangles.Count;
                case PrimitiveType.Obb: return _obbs.Count;
                default: return 0;
            }
        }

        /// <summary>
        /// Grows the storage, if needed, so that <paramref name="n"/> more proxies fit without growing the nodes again. The
        /// arrays of the types still grow on demand. Throws <see cref="ArgumentOutOfRangeException"/> if that takes more than
        /// int.MaxValue nodes.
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
            Array.Resize(ref _refs, c);
            DynamicTree.Grow(ref _state, _nodes);
        }

        /// <summary>Inserts a <see cref="Sphere4"/> and returns its proxy id.</summary>
        public int CreateProxy(in Sphere4 sphere, int userData) => Create<Sphere4, SphereOps>(ref _spheres, PrimitiveType.Sphere, sphere, userData);

        /// <summary>Inserts an <see cref="Aabb"/> and returns its proxy id.</summary>
        public int CreateProxy(in Aabb box, int userData) => Create<Aabb, AabbOps>(ref _boxes, PrimitiveType.Aabb, box, userData);

        /// <summary>Inserts a <see cref="Capsule"/> and returns its proxy id.</summary>
        public int CreateProxy(in Capsule capsule, int userData) => Create<Capsule, CapsuleOps>(ref _capsules, PrimitiveType.Capsule, capsule, userData);

        /// <summary>Inserts a <see cref="Triangle"/> and returns its proxy id.</summary>
        public int CreateProxy(in Triangle triangle, int userData) => Create<Triangle, TriangleOps>(ref _triangles, PrimitiveType.Triangle, triangle, userData);

        /// <summary>Inserts an <see cref="Obb"/> and returns its proxy id.</summary>
        public int CreateProxy(in Obb obb, int userData) => Create<Obb, ObbOps>(ref _obbs, PrimitiveType.Obb, obb, userData);

        /// <summary>
        /// Gives proxy <paramref name="id"/> a new primitive, a <see cref="Sphere4"/>; the old one can be of another type. Reinserts only if
        /// the new one left the proxy's fat box. Returns true if it reinserted.
        /// </summary>
        public bool MoveProxy(int id, in Sphere4 sphere) => Move<Sphere4, SphereOps>(ref _spheres, PrimitiveType.Sphere, id, sphere);

        /// <summary>
        /// Gives proxy <paramref name="id"/> a new primitive, an <see cref="Aabb"/>; the old one can be of another type. Reinserts only if
        /// the new one left the proxy's fat box. Returns true if it reinserted.
        /// </summary>
        public bool MoveProxy(int id, in Aabb box) => Move<Aabb, AabbOps>(ref _boxes, PrimitiveType.Aabb, id, box);

        /// <summary>
        /// Gives proxy <paramref name="id"/> a new primitive, a <see cref="Capsule"/>; the old one can be of another type. Reinserts only if
        /// the new one left the proxy's fat box. Returns true if it reinserted.
        /// </summary>
        public bool MoveProxy(int id, in Capsule capsule) => Move<Capsule, CapsuleOps>(ref _capsules, PrimitiveType.Capsule, id, capsule);

        /// <summary>
        /// Gives proxy <paramref name="id"/> a new primitive, a <see cref="Triangle"/>; the old one can be of another type. Reinserts only if
        /// the new one left the proxy's fat box. Returns true if it reinserted.
        /// </summary>
        public bool MoveProxy(int id, in Triangle triangle) => Move<Triangle, TriangleOps>(ref _triangles, PrimitiveType.Triangle, id, triangle);

        /// <summary>
        /// Gives proxy <paramref name="id"/> a new primitive, an <see cref="Obb"/>; the old one can be of another type. Reinserts only if
        /// the new one left the proxy's fat box. Returns true if it reinserted.
        /// </summary>
        public bool MoveProxy(int id, in Obb obb) => Move<Obb, ObbOps>(ref _obbs, PrimitiveType.Obb, id, obb);

        /// <summary>The <see cref="Sphere4"/> of proxy <paramref name="id"/>, whose <see cref="TypeOf"/> must be <see cref="PrimitiveType.Sphere"/>.</summary>
        public Sphere4 GetSphere(int id) => _spheres.Items[SlotOf(id, PrimitiveType.Sphere)];

        /// <summary>The <see cref="Aabb"/> of proxy <paramref name="id"/>, whose <see cref="TypeOf"/> must be <see cref="PrimitiveType.Aabb"/>.</summary>
        public Aabb GetAabb(int id) => _boxes.Items[SlotOf(id, PrimitiveType.Aabb)];

        /// <summary>The <see cref="Capsule"/> of proxy <paramref name="id"/>, whose <see cref="TypeOf"/> must be <see cref="PrimitiveType.Capsule"/>.</summary>
        public Capsule GetCapsule(int id) => _capsules.Items[SlotOf(id, PrimitiveType.Capsule)];

        /// <summary>The <see cref="Triangle"/> of proxy <paramref name="id"/>, whose <see cref="TypeOf"/> must be <see cref="PrimitiveType.Triangle"/>.</summary>
        public Triangle GetTriangle(int id) => _triangles.Items[SlotOf(id, PrimitiveType.Triangle)];

        /// <summary>The <see cref="Obb"/> of proxy <paramref name="id"/>, whose <see cref="TypeOf"/> must be <see cref="PrimitiveType.Obb"/>.</summary>
        public Obb GetObb(int id) => _obbs.Items[SlotOf(id, PrimitiveType.Obb)];

        /// <summary>Type of the primitive of proxy <paramref name="id"/>.</summary>
        public PrimitiveType TypeOf(int id)
        {
            CheckProxy(id);
            return _refs[id].Type;
        }

        private int SlotOf(int id, PrimitiveType type)
        {
            CheckProxy(id);
            if (_refs[id].Type != type) throw new ArgumentException($"{id} holds the type {_refs[id].Type}", nameof(id));
            return _refs[id].Index;
        }

        private int Create<T, TOps>(ref Column<T> column, PrimitiveType type, in T primitive, int userData) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            Reserve(1);
            PrimitiveId slot = Add(ref column, type, primitive, _state.Free); // the first free node is the next id
            int id = DynamicTree.AddLeaf(ref _state, _nodes, new TOps().FatBounds(primitive, _state.MarginAbsolute, _state.MarginRelative), userData);
            _refs[id] = slot;
            return id;
        }

        private bool Move<T, TOps>(ref Column<T> column, PrimitiveType type, int id, in T primitive) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            CheckProxy(id);
            PrimitiveId slot = _refs[id];
            if (slot.Type == type) column.Items[slot.Index] = primitive;
            else
            {
                PrimitiveId added = Add(ref column, type, primitive, id);
                Remove(slot);
                _refs[id] = added;
            }
            var ops = new TOps();
            if (_nodes[id].Box.Contains(ops.Bounds(primitive))) return false;
            DynamicTree.ReinsertLeaf(ref _state, _nodes, id, ops.FatBounds(primitive, _state.MarginAbsolute, _state.MarginRelative));
            Reinserts++;
            return true;
        }

        /// <summary>Removes proxy <paramref name="id"/>.</summary>
        public void DestroyProxy(int id)
        {
            CheckProxy(id);
            Remove(_refs[id]);
            DynamicTree.DestroyProxy(ref _state, _nodes, id);
        }

        private static PrimitiveId Add<T>(ref Column<T> column, PrimitiveType type, in T primitive, int proxy)
        {
            int slot = column.Count;
            if (slot >= PrimitiveId.MaxCountPerType) throw new InvalidOperationException($"At most {PrimitiveId.MaxCountPerType} primitives of one type.");
            if (slot == column.Items.Length)
            {
                int c = System.Math.Max(4, slot * 2);
                Array.Resize(ref column.Items, c);
                Array.Resize(ref column.Proxies, c);
            }
            column.Items[slot] = primitive;
            column.Proxies[slot] = proxy;
            column.Count++;
            return new PrimitiveId(type, slot);
        }

        private void Remove(PrimitiveId slot)
        {
            switch (slot.Type)
            {
                case PrimitiveType.Sphere: Remove(ref _spheres, slot); break;
                case PrimitiveType.Aabb: Remove(ref _boxes, slot); break;
                case PrimitiveType.Capsule: Remove(ref _capsules, slot); break;
                case PrimitiveType.Triangle: Remove(ref _triangles, slot); break;
                default: Remove(ref _obbs, slot); break;
            }
        }

        /// <summary>Moves the last primitive of the type into the slot, so the array has no gaps.</summary>
        private void Remove<T>(ref Column<T> column, PrimitiveId slot)
        {
            int last = --column.Count;
            if (slot.Index == last) return;
            int proxy = column.Proxies[last];
            column.Items[slot.Index] = column.Items[last];
            column.Proxies[slot.Index] = proxy;
            _refs[proxy] = slot;
        }

        /// <summary>True if <paramref name="id"/> is a live proxy.</summary>
        public bool IsProxy(int id) => DynamicTree.IsProxy(_state, _nodes, id);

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
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = MixedOps;
            DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.QuerySphere(_state, _nodes, _refs, x, y, z, r, ref ops, ref visitor);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.QueryPoint"/>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = MixedOps;
            DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.QueryPoint(_state, _nodes, _refs, x, y, z, ref ops, ref visitor);
        }

        /// <summary>Visits the user data of every proxy that overlaps <paramref name="volume"/>, such as a <see cref="FrustumVolume"/>.</summary>
        public void Query<TQ, TV>(ref TQ volume, ref TV visitor) where TQ : struct, IMixedVolumeQuery where TV : struct, IHitVisitor
        {
            var mixed = new MixedVolume<TQ, ArrayMixedStore> { Volume = volume, Store = MixedOps.Store };
            DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.Query(_state, _nodes, _refs, ref mixed, ref visitor);
            volume = mixed.Volume;
        }

        /// <summary>
        /// Visits the user data of every proxy that overlaps <paramref name="sphere"/>, by the pair tests of
        /// <see cref="ForEachOverlappingPair"/>: touching is no overlap, and an invalid sphere matches nothing.
        /// </summary>
        public void QueryOverlaps<TV>(in Sphere4 sphere, ref TV visitor) where TV : struct, IHitVisitor => QueryPrimitive<Sphere4, MixedPairs, TV>(sphere, ref visitor);

        /// <summary>
        /// Visits the user data of every proxy that overlaps <paramref name="box"/>, by the pair tests of
        /// <see cref="ForEachOverlappingPair"/>: touching is no overlap, and an invalid box matches nothing.
        /// </summary>
        public void QueryOverlaps<TV>(in Aabb box, ref TV visitor) where TV : struct, IHitVisitor => QueryPrimitive<Aabb, MixedPairs, TV>(box, ref visitor);

        /// <summary>
        /// Visits the user data of every proxy that overlaps <paramref name="capsule"/>, by the pair tests of
        /// <see cref="ForEachOverlappingPair"/>: touching is no overlap, and an invalid capsule matches nothing.
        /// </summary>
        public void QueryOverlaps<TV>(in Capsule capsule, ref TV visitor) where TV : struct, IHitVisitor => QueryPrimitive<Capsule, MixedPairs, TV>(capsule, ref visitor);

        /// <summary>
        /// Visits the user data of every proxy that overlaps <paramref name="triangle"/>, by the pair tests of
        /// <see cref="ForEachOverlappingPair"/>: touching is no overlap, and an invalid triangle matches nothing. A triangle overlaps no other triangle.
        /// </summary>
        public void QueryOverlaps<TV>(in Triangle triangle, ref TV visitor) where TV : struct, IHitVisitor => QueryPrimitive<Triangle, MixedPairs, TV>(triangle, ref visitor);

        /// <summary>
        /// Visits the user data of every proxy that overlaps <paramref name="obb"/>, by the pair tests of
        /// <see cref="ForEachOverlappingPair"/>: touching is no overlap, and an invalid box matches nothing.
        /// </summary>
        public void QueryOverlaps<TV>(in Obb obb, ref TV visitor) where TV : struct, IHitVisitor => QueryPrimitive<Obb, MixedPairs, TV>(obb, ref visitor);

        private void QueryPrimitive<T, TPairs, TV>(in T primitive, ref TV visitor) where TPairs : struct, IPairTests<T> where TV : struct, IHitVisitor
        {
            var volume = new MixedPrimitiveVolume<T, TPairs, ArrayMixedStore> { Primitive = primitive, Ops = MixedOps };
            DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.Query(_state, _nodes, _refs, ref volume, ref visitor);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT)
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.RayCastClosest(_state, _nodes, _refs, ray, maxT, ref ops, out hitT);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            RayCastClosest(new RayQuery(ox, oy, oz, dx, dy, dz), maxT, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF, out double)"/>
        public int RayCastClosest<TF>(in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.RayCastClosest(_state, _nodes, _refs, ray, maxT, ref ops, ref filter, out hitT);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(in RayQuery ray, double maxT)
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.RayCastAny(_state, _nodes, _refs, ray, maxT, ref ops);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) =>
            RayCastAny(new RayQuery(ox, oy, oz, dx, dy, dz), maxT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF)"/>
        public bool RayCastAny<TF>(in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.RayCastAny(_state, _nodes, _refs, ray, maxT, ref ops, ref filter);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.Nearest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, double, double, double, ref TOps, out double)"/>
        public int Nearest(double x, double y, double z, out double distance)
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.Nearest(_state, _nodes, _refs, x, y, z, ref ops, out distance);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.Nearest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, double, double, double, double, ref TOps, out double)"/>
        public int Nearest(double x, double y, double z, double maxDistance, out double distance)
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.Nearest(_state, _nodes, _refs, x, y, z, maxDistance, ref ops, out distance);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.NearestK(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, double, double, double, Span{BvhHit}, double, ref TOps)"/>
        public int NearestK(double x, double y, double z, Span<BvhHit> hits, double maxDistance = double.PositiveInfinity)
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.NearestK(_state, _nodes, _refs, x, y, z, hits, maxDistance, ref ops);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.ForEachOverlappingPair"/>
        public void ForEachOverlappingPair<TP>(ref TP pairs) where TP : struct, IPairVisitor
        {
            var ops = MixedOps;
            DynamicTree<PrimitiveId, MixedOps<ArrayMixedStore>>.ForEachOverlappingPair(_state, _nodes, _refs, ref ops, ref pairs);
        }

        /// <summary>Returns the number of leaves, or -1 if the structure is inconsistent.</summary>
        public int Validate() => DynamicTree.Validate(_state, _nodes);
    }
}
