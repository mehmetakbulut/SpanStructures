using System;
using System.Diagnostics;
using Unity.Collections;
using Unity.Jobs;

namespace SpanStructures
{
    /// <summary>
    /// Native owner of a dynamic tree over primitives of any mix of types: the Unity counterpart of
    /// <see cref="DynamicMixedTree"/>, with the same proxy ids and results for the same calls. Every method runs on the main
    /// thread and inside Burst jobs.
    /// <para>
    /// Pass the tree to a job as a field: with <c>[ReadOnly]</c> for queries, so several query jobs can run at once, and
    /// without it to create, move or destroy proxies. Fat boxes must not contain NaN, as for
    /// <see cref="DynamicTree{T, TOps}"/>.
    /// </para>
    /// <para>
    /// While Unity's collection checks are on, methods that take an id throw if it is not a live proxy. While they are
    /// off, DestroyProxy and MoveProxy ignore such ids and the results of the methods that read a proxy are undefined.
    /// </para>
    /// </summary>
    public struct NativeDynamicMixedTree : INativeDisposable
    {
        /// <summary>The primitives of one type, without gaps, and the proxy of each.</summary>
        private struct Column<T> where T : unmanaged
        {
            public NativeList<T> Items;
            public NativeList<int> Proxies;

            public Column(AllocatorManager.AllocatorHandle allocator)
            {
                Items = new NativeList<T>(1, allocator);
                Proxies = new NativeList<int>(1, allocator);
            }

            public void Dispose()
            {
                Items.Dispose();
                Proxies.Dispose();
            }

            public JobHandle Dispose(JobHandle inputDeps) => JobHandle.CombineDependencies(Items.Dispose(inputDeps), Proxies.Dispose(inputDeps));
        }

        private NativeList<DynamicTreeNode> m_Nodes;
        private NativeList<PrimitiveId> m_Refs;
        private Column<Sphere4> m_Spheres;
        private Column<Aabb> m_Boxes;
        private Column<Capsule> m_Capsules;
        private Column<Triangle> m_Triangles;
        private Column<Obb> m_Obbs;
        private NativeReference<DynamicTreeState> m_State;
        private NativeReference<int> m_Reinserts;

        /// <param name="capacity">Number of nodes to allocate up front (at least 4); a proxy needs about two.</param>
        /// <param name="allocator">Allocator of the lists and the header.</param>
        /// <param name="marginAbsolute">Fat-box margin; <see cref="IPrimitiveOps{T}.FatBounds"/> of each type defines how it applies.</param>
        /// <param name="marginRelative">Fat-box margin relative to the primitive's size.</param>
        public NativeDynamicMixedTree(int capacity, AllocatorManager.AllocatorHandle allocator, double marginAbsolute = 0, double marginRelative = 0)
        {
            if (capacity < 4) capacity = 4;
            m_Nodes = new NativeList<DynamicTreeNode>(capacity, allocator);
            m_Nodes.Resize(capacity, NativeArrayOptions.ClearMemory);
            m_Refs = new NativeList<PrimitiveId>(capacity, allocator);
            m_Refs.Resize(capacity, NativeArrayOptions.ClearMemory);
            m_Spheres = new Column<Sphere4>(allocator);
            m_Boxes = new Column<Aabb>(allocator);
            m_Capsules = new Column<Capsule>(allocator);
            m_Triangles = new Column<Triangle>(allocator);
            m_Obbs = new Column<Obb>(allocator);
            m_State = new NativeReference<DynamicTreeState>(allocator);
            m_Reinserts = new NativeReference<int>(allocator);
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
        /// <summary>Number of <c>MoveProxy</c> calls that reinserted the proxy.</summary>
        public int Reinserts => m_Reinserts.Value;

        /// <summary>Copy of the tree's header.</summary>
        public DynamicTreeState State => m_State.Value;
        /// <summary>All allocated nodes, including free ones (Height -1).</summary>
        public NativeArray<DynamicTreeNode>.ReadOnly Nodes => m_Nodes.AsArray().AsReadOnly();

        private ReadOnlySpan<DynamicTreeNode> NodeSpan => m_Nodes.AsArray().AsReadOnlySpan();
        private ReadOnlySpan<PrimitiveId> RefSpan => m_Refs.AsArray().AsReadOnlySpan();

        private MixedOps<NativeMixedStore> MixedOps => new MixedOps<NativeMixedStore>
        {
            Store = new NativeMixedStore
            {
                Spheres = m_Spheres.Items.AsArray(), Boxes = m_Boxes.Items.AsArray(), Capsules = m_Capsules.Items.AsArray(),
                Triangles = m_Triangles.Items.AsArray(), Obbs = m_Obbs.Items.AsArray()
            }
        };

        /// <summary>Number of live proxies of one type.</summary>
        public int CountOf(PrimitiveType type)
        {
            switch (type)
            {
                case PrimitiveType.Sphere: return m_Spheres.Items.Length;
                case PrimitiveType.Aabb: return m_Boxes.Items.Length;
                case PrimitiveType.Capsule: return m_Capsules.Items.Length;
                case PrimitiveType.Triangle: return m_Triangles.Items.Length;
                case PrimitiveType.Obb: return m_Obbs.Items.Length;
                default: return 0;
            }
        }

        /// <summary>
        /// Grows the storage, if needed, so that <paramref name="n"/> more proxies fit without growing the nodes again. The
        /// lists of the types still grow on demand. If that takes more than int.MaxValue nodes, throws while Unity's
        /// collection checks are on and does nothing while they are off.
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
            m_Refs.Resize(capacity, NativeArrayOptions.ClearMemory);
            DynamicTree.Grow(ref s, m_Nodes.AsArray().AsSpan());
            m_State.Value = s;
        }

        /// <summary>Inserts a <see cref="Sphere4"/> and returns its proxy id. If the tree cannot grow, throws while Unity's collection checks are on and returns <see cref="DynamicTree.Null"/> while they are off.</summary>
        public int CreateProxy(in Sphere4 sphere, int userData) => Create<Sphere4, SphereOps>(m_Spheres, PrimitiveType.Sphere, sphere, userData);

        /// <summary>Inserts an <see cref="Aabb"/> and returns its proxy id. If the tree cannot grow, throws while Unity's collection checks are on and returns <see cref="DynamicTree.Null"/> while they are off.</summary>
        public int CreateProxy(in Aabb box, int userData) => Create<Aabb, AabbOps>(m_Boxes, PrimitiveType.Aabb, box, userData);

        /// <summary>Inserts a <see cref="Capsule"/> and returns its proxy id. If the tree cannot grow, throws while Unity's collection checks are on and returns <see cref="DynamicTree.Null"/> while they are off.</summary>
        public int CreateProxy(in Capsule capsule, int userData) => Create<Capsule, CapsuleOps>(m_Capsules, PrimitiveType.Capsule, capsule, userData);

        /// <summary>Inserts a <see cref="Triangle"/> and returns its proxy id. If the tree cannot grow, throws while Unity's collection checks are on and returns <see cref="DynamicTree.Null"/> while they are off.</summary>
        public int CreateProxy(in Triangle triangle, int userData) => Create<Triangle, TriangleOps>(m_Triangles, PrimitiveType.Triangle, triangle, userData);

        /// <summary>Inserts an <see cref="Obb"/> and returns its proxy id. If the tree cannot grow, throws while Unity's collection checks are on and returns <see cref="DynamicTree.Null"/> while they are off.</summary>
        public int CreateProxy(in Obb obb, int userData) => Create<Obb, ObbOps>(m_Obbs, PrimitiveType.Obb, obb, userData);

        /// <summary>
        /// Gives proxy <paramref name="id"/> a new primitive, a <see cref="Sphere4"/>; the old one can be of another type. Reinserts only if
        /// the new one left the proxy's fat box. Returns true if it reinserted.
        /// </summary>
        public bool MoveProxy(int id, in Sphere4 sphere) => Move<Sphere4, SphereOps>(m_Spheres, PrimitiveType.Sphere, id, sphere);

        /// <summary>
        /// Gives proxy <paramref name="id"/> a new primitive, an <see cref="Aabb"/>; the old one can be of another type. Reinserts only if
        /// the new one left the proxy's fat box. Returns true if it reinserted.
        /// </summary>
        public bool MoveProxy(int id, in Aabb box) => Move<Aabb, AabbOps>(m_Boxes, PrimitiveType.Aabb, id, box);

        /// <summary>
        /// Gives proxy <paramref name="id"/> a new primitive, a <see cref="Capsule"/>; the old one can be of another type. Reinserts only if
        /// the new one left the proxy's fat box. Returns true if it reinserted.
        /// </summary>
        public bool MoveProxy(int id, in Capsule capsule) => Move<Capsule, CapsuleOps>(m_Capsules, PrimitiveType.Capsule, id, capsule);

        /// <summary>
        /// Gives proxy <paramref name="id"/> a new primitive, a <see cref="Triangle"/>; the old one can be of another type. Reinserts only if
        /// the new one left the proxy's fat box. Returns true if it reinserted.
        /// </summary>
        public bool MoveProxy(int id, in Triangle triangle) => Move<Triangle, TriangleOps>(m_Triangles, PrimitiveType.Triangle, id, triangle);

        /// <summary>
        /// Gives proxy <paramref name="id"/> a new primitive, an <see cref="Obb"/>; the old one can be of another type. Reinserts only if
        /// the new one left the proxy's fat box. Returns true if it reinserted.
        /// </summary>
        public bool MoveProxy(int id, in Obb obb) => Move<Obb, ObbOps>(m_Obbs, PrimitiveType.Obb, id, obb);

        /// <summary>The <see cref="Sphere4"/> of proxy <paramref name="id"/>, whose <see cref="TypeOf"/> must be <see cref="PrimitiveType.Sphere"/>.</summary>
        public Sphere4 GetSphere(int id) => m_Spheres.Items[SlotOf(id, PrimitiveType.Sphere)];

        /// <summary>The <see cref="Aabb"/> of proxy <paramref name="id"/>, whose <see cref="TypeOf"/> must be <see cref="PrimitiveType.Aabb"/>.</summary>
        public Aabb GetAabb(int id) => m_Boxes.Items[SlotOf(id, PrimitiveType.Aabb)];

        /// <summary>The <see cref="Capsule"/> of proxy <paramref name="id"/>, whose <see cref="TypeOf"/> must be <see cref="PrimitiveType.Capsule"/>.</summary>
        public Capsule GetCapsule(int id) => m_Capsules.Items[SlotOf(id, PrimitiveType.Capsule)];

        /// <summary>The <see cref="Triangle"/> of proxy <paramref name="id"/>, whose <see cref="TypeOf"/> must be <see cref="PrimitiveType.Triangle"/>.</summary>
        public Triangle GetTriangle(int id) => m_Triangles.Items[SlotOf(id, PrimitiveType.Triangle)];

        /// <summary>The <see cref="Obb"/> of proxy <paramref name="id"/>, whose <see cref="TypeOf"/> must be <see cref="PrimitiveType.Obb"/>.</summary>
        public Obb GetObb(int id) => m_Obbs.Items[SlotOf(id, PrimitiveType.Obb)];

        /// <summary>Type of the primitive of proxy <paramref name="id"/>.</summary>
        public PrimitiveType TypeOf(int id)
        {
            CheckProxy(id);
            return m_Refs[id].Type;
        }

        private int SlotOf(int id, PrimitiveType type)
        {
            CheckProxy(id);
            CheckType(m_Refs[id].Type, type);
            return m_Refs[id].Index;
        }

        private int Create<T, TOps>(Column<T> column, PrimitiveType type, in T primitive, int userData) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            Reserve(1);
            DynamicTreeState s = m_State.Value;
            CheckRoom(column.Items.Length);
            if (DynamicTree.NeedsCapacity(s) || column.Items.Length >= PrimitiveId.MaxCountPerType) return DynamicTree.Null;
            PrimitiveId slot = Add(column, type, primitive, s.Free); // the first free node is the next id
            int id = DynamicTree.AddLeaf(ref s, m_Nodes.AsArray().AsSpan(), new TOps().FatBounds(primitive, s.MarginAbsolute, s.MarginRelative), userData);
            m_Refs[id] = slot;
            m_State.Value = s;
            return id;
        }

        private bool Move<T, TOps>(Column<T> column, PrimitiveType type, int id, in T primitive) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            CheckProxy(id);
            if (!IsProxy(id)) return false;
            PrimitiveId slot = m_Refs[id];
            if (slot.Type == type) column.Items[slot.Index] = primitive;
            else
            {
                CheckRoom(column.Items.Length);
                if (column.Items.Length >= PrimitiveId.MaxCountPerType) return false;
                PrimitiveId added = Add(column, type, primitive, id);
                Remove(slot);
                m_Refs[id] = added;
            }
            var ops = new TOps();
            Span<DynamicTreeNode> nodes = m_Nodes.AsArray().AsSpan();
            if (nodes[id].Box.Contains(ops.Bounds(primitive))) return false;
            DynamicTreeState s = m_State.Value;
            DynamicTree.ReinsertLeaf(ref s, nodes, id, ops.FatBounds(primitive, s.MarginAbsolute, s.MarginRelative));
            m_State.Value = s;
            m_Reinserts.Value++;
            return true;
        }

        /// <summary>Removes proxy <paramref name="id"/>.</summary>
        public void DestroyProxy(int id)
        {
            CheckProxy(id);
            if (!IsProxy(id)) return;
            Remove(m_Refs[id]);
            DynamicTreeState s = m_State.Value;
            DynamicTree.DestroyProxy(ref s, m_Nodes.AsArray().AsSpan(), id);
            m_State.Value = s;
        }

        private static PrimitiveId Add<T>(Column<T> column, PrimitiveType type, in T primitive, int proxy) where T : unmanaged
        {
            column.Items.Add(primitive);
            column.Proxies.Add(proxy);
            return new PrimitiveId(type, column.Items.Length - 1);
        }

        private void Remove(PrimitiveId slot)
        {
            switch (slot.Type)
            {
                case PrimitiveType.Sphere: Remove(m_Spheres, slot); break;
                case PrimitiveType.Aabb: Remove(m_Boxes, slot); break;
                case PrimitiveType.Capsule: Remove(m_Capsules, slot); break;
                case PrimitiveType.Triangle: Remove(m_Triangles, slot); break;
                default: Remove(m_Obbs, slot); break;
            }
        }

        /// <summary>Moves the last primitive of the type into the slot, so the list has no gaps.</summary>
        private void Remove<T>(Column<T> column, PrimitiveId slot) where T : unmanaged
        {
            int last = column.Items.Length - 1;
            if (slot.Index != last) m_Refs[column.Proxies[last]] = slot;
            column.Items.RemoveAtSwapBack(slot.Index);
            column.Proxies.RemoveAtSwapBack(slot.Index);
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
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = MixedOps;
            DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.QuerySphere(m_State.Value, NodeSpan, RefSpan, x, y, z, r, ref ops, ref visitor);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.QueryPoint"/>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = MixedOps;
            DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.QueryPoint(m_State.Value, NodeSpan, RefSpan, x, y, z, ref ops, ref visitor);
        }

        /// <summary>Visits the user data of every proxy that overlaps <paramref name="volume"/>, such as a <see cref="FrustumVolume"/>.</summary>
        public void Query<TQ, TV>(ref TQ volume, ref TV visitor) where TQ : struct, IMixedVolumeQuery where TV : struct, IHitVisitor
        {
            var mixed = new MixedVolume<TQ, NativeMixedStore> { Volume = volume, Store = MixedOps.Store };
            DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.Query(m_State.Value, NodeSpan, RefSpan, ref mixed, ref visitor);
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
            var volume = new MixedPrimitiveVolume<T, TPairs, NativeMixedStore> { Primitive = primitive, Ops = MixedOps };
            DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.Query(m_State.Value, NodeSpan, RefSpan, ref volume, ref visitor);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT)
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.RayCastClosest(m_State.Value, NodeSpan, RefSpan, ray, maxT, ref ops, out hitT);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            RayCastClosest(new RayQuery(ox, oy, oz, dx, dy, dz), maxT, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF, out double)"/>
        public int RayCastClosest<TF>(in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.RayCastClosest(m_State.Value, NodeSpan, RefSpan, ray, maxT, ref ops, ref filter, out hitT);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(in RayQuery ray, double maxT)
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.RayCastAny(m_State.Value, NodeSpan, RefSpan, ray, maxT, ref ops);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) =>
            RayCastAny(new RayQuery(ox, oy, oz, dx, dy, dz), maxT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF)"/>
        public bool RayCastAny<TF>(in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.RayCastAny(m_State.Value, NodeSpan, RefSpan, ray, maxT, ref ops, ref filter);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.Nearest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, double, double, double, ref TOps, out double)"/>
        public int Nearest(double x, double y, double z, out double distance)
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.Nearest(m_State.Value, NodeSpan, RefSpan, x, y, z, ref ops, out distance);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.Nearest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, double, double, double, double, ref TOps, out double)"/>
        public int Nearest(double x, double y, double z, double maxDistance, out double distance)
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.Nearest(m_State.Value, NodeSpan, RefSpan, x, y, z, maxDistance, ref ops, out distance);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.NearestK(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, double, double, double, Span{BvhHit}, double, ref TOps)"/>
        public int NearestK(double x, double y, double z, Span<BvhHit> hits, double maxDistance = double.PositiveInfinity)
        {
            var ops = MixedOps;
            return DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.NearestK(m_State.Value, NodeSpan, RefSpan, x, y, z, hits, maxDistance, ref ops);
        }

        /// <inheritdoc cref="DynamicTree{T, TOps}.ForEachOverlappingPair"/>
        public void ForEachOverlappingPair<TP>(ref TP pairs) where TP : struct, IPairVisitor
        {
            var ops = MixedOps;
            DynamicTree<PrimitiveId, MixedOps<NativeMixedStore>>.ForEachOverlappingPair(m_State.Value, NodeSpan, RefSpan, ref ops, ref pairs);
        }

        /// <summary>Returns the number of leaves, or -1 if the structure is inconsistent.</summary>
        public int Validate() => DynamicTree.Validate(m_State.Value, NodeSpan);

        /// <summary>Frees the lists, the header and the reinsert counter.</summary>
        public void Dispose()
        {
            m_Nodes.Dispose();
            m_Refs.Dispose();
            m_Spheres.Dispose();
            m_Boxes.Dispose();
            m_Capsules.Dispose();
            m_Triangles.Dispose();
            m_Obbs.Dispose();
            m_State.Dispose();
            m_Reinserts.Dispose();
        }

        /// <summary>
        /// Schedules freeing the lists, the header and the reinsert counter after <paramref name="inputDeps"/> and returns
        /// the handle of that work.
        /// </summary>
        public JobHandle Dispose(JobHandle inputDeps)
        {
            JobHandle tree = JobHandle.CombineDependencies(
                JobHandle.CombineDependencies(m_Nodes.Dispose(inputDeps), m_Refs.Dispose(inputDeps)), m_State.Dispose(inputDeps), m_Reinserts.Dispose(inputDeps));
            JobHandle prims = JobHandle.CombineDependencies(
                JobHandle.CombineDependencies(m_Spheres.Dispose(inputDeps), m_Boxes.Dispose(inputDeps), m_Capsules.Dispose(inputDeps)),
                m_Triangles.Dispose(inputDeps), m_Obbs.Dispose(inputDeps));
            return JobHandle.CombineDependencies(tree, prims);
        }

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private static void CheckReserve(long nodes)
        {
            if (nodes > int.MaxValue)
                throw new ArgumentOutOfRangeException("n", "The tree cannot hold more than int.MaxValue nodes.");
        }

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private static void CheckRoom(int count)
        {
            if (count >= PrimitiveId.MaxCountPerType)
                throw new InvalidOperationException("The tree holds PrimitiveId.MaxCountPerType primitives of the type.");
        }

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private static void CheckType(PrimitiveType actual, PrimitiveType expected)
        {
            if (actual != expected) throw new ArgumentException("The proxy holds a primitive of another type.", "id");
        }

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private void CheckProxy(int id)
        {
            if (!DynamicTree.IsProxy(m_State.Value, NodeSpan, id))
                throw new ArgumentException("Id is not a live proxy.", nameof(id));
        }
    }
}
