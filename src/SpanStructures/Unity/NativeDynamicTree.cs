using System;
using System.Diagnostics;
using Unity.Collections;
using Unity.Jobs;

namespace SpanStructures
{
    /// <summary>
    /// Native owner of a <see cref="DynamicTree"/>: the Unity counterpart of <see cref="DynamicSphereTree"/>, growing
    /// its storage on demand. Every method runs on the main thread and inside Burst jobs; the tree's header lives in a
    /// NativeReference, so changes made in one job are seen by the jobs that depend on it.
    /// <para>
    /// Pass the tree to a job as a field: with <c>[ReadOnly]</c> for queries, so several query jobs can run at once,
    /// and without it to create, move or destroy proxies. Proxy ids are the same as a <see cref="DynamicSphereTree"/>
    /// would return for the same calls. Methods that take an id throw for ids that are not live proxies while Unity's
    /// collection checks are on. Spheres must be finite, as for <see cref="DynamicTree"/>.
    /// </para>
    /// </summary>
    public struct NativeDynamicTree : INativeDisposable
    {
        private NativeList<DynamicTreeNode> m_Nodes;
        private NativeList<Sphere4> m_Spheres;
        private NativeReference<DynamicTreeState> m_State;

        /// <param name="capacity">Number of nodes to allocate up front (at least 4); a proxy needs about two.</param>
        /// <param name="allocator">Allocator of the node and sphere lists and the header.</param>
        /// <param name="marginAbsolute">Fat-box margin added to every radius.</param>
        /// <param name="marginRelative">Fat-box margin as a multiple of the radius.</param>
        public NativeDynamicTree(int capacity, AllocatorManager.AllocatorHandle allocator, double marginAbsolute = 0, double marginRelative = 0)
        {
            if (capacity < 4) capacity = 4;
            m_Nodes = new NativeList<DynamicTreeNode>(capacity, allocator);
            m_Nodes.Resize(capacity, NativeArrayOptions.ClearMemory);
            m_Spheres = new NativeList<Sphere4>(capacity, allocator);
            m_Spheres.Resize(capacity, NativeArrayOptions.ClearMemory);
            m_State = new NativeReference<DynamicTreeState>(allocator);
            var state = default(DynamicTreeState);
            DynamicTree.Initialize(ref state, m_Nodes.AsArray().AsSpan(), marginAbsolute, marginRelative);
            m_State.Value = state;
        }

        public bool IsCreated => m_State.IsCreated;
        public int ProxyCount => m_State.Value.ProxyCount;
        public int NodeCount => m_State.Value.NodeCount;
        /// <summary>Allocated nodes, used and free.</summary>
        public int Capacity => m_State.Value.Capacity;
        public int Height
        {
            get
            {
                int root = m_State.Value.Root;
                return root == DynamicTree.Null ? 0 : m_Nodes[root].Height;
            }
        }

        public DynamicTreeState State => m_State.Value;
        /// <summary>All allocated nodes, including free ones (Height -1).</summary>
        public NativeArray<DynamicTreeNode>.ReadOnly Nodes => m_Nodes.AsArray().AsReadOnly();
        /// <summary>Exact spheres indexed by proxy id; entries of free nodes are stale.</summary>
        public NativeArray<Sphere4>.ReadOnly Spheres => m_Spheres.AsArray().AsReadOnly();

        private ReadOnlySpan<DynamicTreeNode> NodeSpan => m_Nodes.AsArray().AsReadOnlySpan();
        private ReadOnlySpan<Sphere4> SphereSpan => m_Spheres.AsArray().AsReadOnlySpan();

        /// <summary>Grows the storage, if needed, so that <paramref name="proxies"/> more proxies fit without growing again.</summary>
        public void Reserve(int proxies)
        {
            DynamicTreeState s = m_State.Value;
            if (!DynamicTree.NeedsCapacity(s, proxies)) return;
            int capacity = m_Nodes.Length;
            while (capacity < s.NodeCount + 2 * proxies) capacity *= 2;
            m_Nodes.Resize(capacity, NativeArrayOptions.ClearMemory);
            m_Spheres.Resize(capacity, NativeArrayOptions.ClearMemory);
            DynamicTree.Grow(ref s, m_Nodes.AsArray().AsSpan());
            m_State.Value = s;
        }

        /// <summary>Inserts a proxy and returns its id.</summary>
        public int CreateProxy(in Sphere4 sphere, int userData)
        {
            Reserve(1);
            DynamicTreeState s = m_State.Value;
            int id = DynamicTree.CreateProxy(ref s, m_Nodes.AsArray().AsSpan(), m_Spheres.AsArray().AsSpan(), sphere, userData);
            m_State.Value = s;
            return id;
        }

        public void DestroyProxy(int id)
        {
            CheckProxy(id);
            DynamicTreeState s = m_State.Value;
            DynamicTree.DestroyProxy(ref s, m_Nodes.AsArray().AsSpan(), id);
            m_State.Value = s;
        }

        /// <summary>Updates the exact sphere; reinserts only if it left its fat box. Returns true if it reinserted.</summary>
        public bool MoveProxy(int id, in Sphere4 sphere)
        {
            CheckProxy(id);
            DynamicTreeState s = m_State.Value;
            bool moved = DynamicTree.MoveProxy(ref s, m_Nodes.AsArray().AsSpan(), m_Spheres.AsArray().AsSpan(), id, sphere);
            m_State.Value = s;
            return moved;
        }

        public int GetUserData(int id)
        {
            CheckProxy(id);
            return DynamicTree.GetUserData(NodeSpan, id);
        }

        /// <summary>True if <paramref name="id"/> is a live proxy.</summary>
        public bool IsProxy(int id) => DynamicTree.IsProxy(m_State.Value, NodeSpan, id);

        /// <inheritdoc cref="DynamicTree.QuerySphere"/>
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            DynamicTree.QuerySphere(m_State.Value, NodeSpan, SphereSpan, x, y, z, r, ref visitor);

        /// <summary>Visits the user data of every proxy whose sphere strictly contains the point.</summary>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            DynamicTree.QueryPoint(m_State.Value, NodeSpan, SphereSpan, x, y, z, ref visitor);

        /// <inheritdoc cref="DynamicTree.RayCastClosest"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            DynamicTree.RayCastClosest(m_State.Value, NodeSpan, SphereSpan, ox, oy, oz, dx, dy, dz, maxT, out hitT);

        /// <summary>Returns the number of leaves, or -1 if the structure is inconsistent.</summary>
        public int Validate() => DynamicTree.Validate(m_State.Value, NodeSpan);

        public void Dispose()
        {
            m_Nodes.Dispose();
            m_Spheres.Dispose();
            m_State.Dispose();
        }

        public JobHandle Dispose(JobHandle inputDeps) =>
            JobHandle.CombineDependencies(m_Nodes.Dispose(inputDeps), m_Spheres.Dispose(inputDeps), m_State.Dispose(inputDeps));

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private void CheckProxy(int id)
        {
            if (!DynamicTree.IsProxy(m_State.Value, NodeSpan, id))
                throw new ArgumentException("Id is not a live proxy.", nameof(id));
        }
    }
}
