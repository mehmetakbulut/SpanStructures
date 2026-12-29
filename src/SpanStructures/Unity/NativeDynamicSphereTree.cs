using System;
using Unity.Collections;
using Unity.Jobs;

namespace SpanStructures
{
    /// <summary>
    /// <see cref="NativeDynamicPrimitiveTree{T, TOps}"/> over spheres: the Unity counterpart of <see cref="DynamicSphereTree"/>,
    /// with the same methods and rules. Spheres need not be finite, as for <see cref="DynamicTree"/>. The sphere jobs,
    /// such as <see cref="DynamicSphereTreeQuerySpheresJob"/>, take this type.
    /// </summary>
    public struct NativeDynamicSphereTree : INativeDisposable
    {
        private NativeDynamicPrimitiveTree<Sphere4, SphereOps> m_Tree;

        /// <param name="capacity">Number of nodes to allocate up front (at least 4); a proxy needs about two.</param>
        /// <param name="allocator">Allocator of the node and sphere lists and the header.</param>
        /// <param name="marginAbsolute">Fat-box margin added to every radius.</param>
        /// <param name="marginRelative">Fat-box margin as a multiple of the radius.</param>
        public NativeDynamicSphereTree(int capacity, AllocatorManager.AllocatorHandle allocator, double marginAbsolute = 0, double marginRelative = 0)
        {
            m_Tree = new NativeDynamicPrimitiveTree<Sphere4, SphereOps>(capacity, allocator, marginAbsolute, marginRelative);
        }

        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.IsCreated"/>
        public bool IsCreated => m_Tree.IsCreated;
        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.ProxyCount"/>
        public int ProxyCount => m_Tree.ProxyCount;
        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.NodeCount"/>
        public int NodeCount => m_Tree.NodeCount;
        /// <summary>Allocated nodes, used and free.</summary>
        public int Capacity => m_Tree.Capacity;
        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.Height"/>
        public int Height => m_Tree.Height;
        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.Reinserts"/>
        public int Reinserts => m_Tree.Reinserts;

        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.State"/>
        public DynamicTreeState State => m_Tree.State;
        /// <summary>All allocated nodes, including free ones (Height -1).</summary>
        public NativeArray<DynamicTreeNode>.ReadOnly Nodes => m_Tree.Nodes;
        /// <summary>Exact spheres indexed by proxy id; entries of free nodes are stale.</summary>
        public NativeArray<Sphere4>.ReadOnly Primitives => m_Tree.Primitives;

        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.Reserve"/>
        public void Reserve(int n) => m_Tree.Reserve(n);

        /// <summary>Inserts a proxy and returns its id.</summary>
        public int CreateProxy(in Sphere4 sphere, int userData) => m_Tree.CreateProxy(sphere, userData);

        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.DestroyProxy"/>
        public void DestroyProxy(int id) => m_Tree.DestroyProxy(id);

        /// <summary>Updates the exact sphere; reinserts only if it left its fat box. Returns true if it reinserted.</summary>
        public bool MoveProxy(int id, in Sphere4 sphere) => m_Tree.MoveProxy(id, sphere);

        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.GetUserData"/>
        public int GetUserData(int id) => m_Tree.GetUserData(id);

        /// <summary>True if <paramref name="id"/> is a live proxy.</summary>
        public bool IsProxy(int id) => m_Tree.IsProxy(id);

        /// <inheritdoc cref="DynamicTree.QuerySphere"/>
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            m_Tree.QuerySphere(x, y, z, r, ref visitor);

        /// <summary>Visits the user data of every proxy whose sphere strictly contains the point.</summary>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            m_Tree.QueryPoint(x, y, z, ref visitor);

        /// <inheritdoc cref="DynamicTree{T, TOps}.Query"/>
        public void Query<TQ, TV>(ref TQ volume, ref TV visitor) where TQ : struct, IVolumeQuery<Sphere4> where TV : struct, IHitVisitor =>
            m_Tree.Query(ref volume, ref visitor);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT) => m_Tree.RayCastClosest(ray, maxT, out hitT);

        /// <inheritdoc cref="DynamicTree.RayCastClosest(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{Sphere4}, double, double, double, double, double, double, double, out double)"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            m_Tree.RayCastClosest(ox, oy, oz, dx, dy, dz, maxT, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastClosest{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF, out double)"/>
        public int RayCastClosest<TF>(in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter =>
            m_Tree.RayCastClosest(ray, maxT, ref filter, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(in RayQuery ray, double maxT) => m_Tree.RayCastAny(ray, maxT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) =>
            m_Tree.RayCastAny(ox, oy, oz, dx, dy, dz, maxT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.RayCastAny{TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, in RayQuery, double, ref TOps, ref TF)"/>
        public bool RayCastAny<TF>(in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter =>
            m_Tree.RayCastAny(ray, maxT, ref filter);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastClosest{TQ}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double, out double)"/>
        public int CastClosest<TQ>(ref TQ cast, double maxT, out double hitT) where TQ : struct, ICastQuery<Sphere4> =>
            m_Tree.CastClosest(ref cast, maxT, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastClosest{TQ, TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double, ref TF, out double)"/>
        public int CastClosest<TQ, TF>(ref TQ cast, double maxT, ref TF filter, out double hitT)
            where TQ : struct, ICastQuery<Sphere4> where TF : struct, IRayFilter =>
            m_Tree.CastClosest(ref cast, maxT, ref filter, out hitT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastAny{TQ}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double)"/>
        public bool CastAny<TQ>(ref TQ cast, double maxT) where TQ : struct, ICastQuery<Sphere4> =>
            m_Tree.CastAny(ref cast, maxT);

        /// <inheritdoc cref="DynamicTree{T, TOps}.CastAny{TQ, TF}(in DynamicTreeState, ReadOnlySpan{DynamicTreeNode}, ReadOnlySpan{T}, ref TQ, double, ref TF)"/>
        public bool CastAny<TQ, TF>(ref TQ cast, double maxT, ref TF filter)
            where TQ : struct, ICastQuery<Sphere4> where TF : struct, IRayFilter =>
            m_Tree.CastAny(ref cast, maxT, ref filter);

        /// <summary>Returns the number of leaves, or -1 if the structure is inconsistent.</summary>
        public int Validate() => m_Tree.Validate();

        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.Dispose()"/>
        public void Dispose() => m_Tree.Dispose();

        /// <inheritdoc cref="NativeDynamicPrimitiveTree{T, TOps}.Dispose(JobHandle)"/>
        public JobHandle Dispose(JobHandle inputDeps) => m_Tree.Dispose(inputDeps);
    }
}
