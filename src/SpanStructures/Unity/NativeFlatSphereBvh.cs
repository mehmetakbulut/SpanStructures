using System;
using Unity.Collections;
using Unity.Jobs;

namespace SpanStructures
{
    /// <summary>
    /// <see cref="NativeFlatPrimitiveBvh{T, TOps}"/> over spheres: the Unity counterpart of <see cref="FlatSphereBvh"/>, with the
    /// same methods and rules. The sphere jobs, such as <see cref="FlatSphereBvhBuildJob"/>, take this type.
    /// </summary>
    public struct NativeFlatSphereBvh : INativeDisposable
    {
        private NativeFlatPrimitiveBvh<Sphere4, SphereOps> m_Tree;

        /// <param name="initialCapacity">Number of spheres to reserve storage for; the lists grow on demand.</param>
        /// <param name="allocator">Allocator of the lists and the build counter.</param>
        /// <param name="leafSize">Maximum number of spheres per leaf.</param>
        public NativeFlatSphereBvh(int initialCapacity, AllocatorManager.AllocatorHandle allocator, int leafSize = FlatBvh.DefaultLeafSize)
        {
            m_Tree = new NativeFlatPrimitiveBvh<Sphere4, SphereOps>(initialCapacity, allocator, leafSize);
        }

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.IsCreated"/>
        public bool IsCreated => m_Tree.IsCreated;
        /// <summary>Maximum number of spheres per leaf.</summary>
        public int LeafSize => m_Tree.LeafSize;
        /// <summary>Number of spheres the tree was built over.</summary>
        public int Count => m_Tree.Count;
        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.NodeCount"/>
        public int NodeCount => m_Tree.NodeCount;
        /// <summary>Number of builds so far, including those by <see cref="Update(ReadOnlySpan{Sphere4}, double)"/> and <see cref="RefitOrRebuild"/>.</summary>
        public int Rebuilds => m_Tree.Rebuilds;

        /// <summary>The built nodes in depth-first order.</summary>
        public NativeArray<FlatBvhNode>.ReadOnly Nodes => m_Tree.Nodes;
        /// <summary>The spheres in leaf order.</summary>
        public NativeArray<Sphere4>.ReadOnly Primitives => m_Tree.Primitives;
        /// <summary>Input index of each sphere in leaf order.</summary>
        public NativeArray<int>.ReadOnly LeafToInput => m_Tree.LeafToInput;
        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.InputToLeaf"/>
        public NativeArray<int>.ReadOnly InputToLeaf => m_Tree.InputToLeaf;

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.Build(ReadOnlySpan{T})"/>
        public void Build(ReadOnlySpan<Sphere4> input) => m_Tree.Build(input);

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.Build(ReadOnlySpan{T})"/>
        public void Build(NativeArray<Sphere4> input) => m_Tree.Build(input);

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.Update(ReadOnlySpan{T}, double)"/>
        public bool Update(ReadOnlySpan<Sphere4> input, double rebuildThreshold = FlatBvh.DefaultRebuildThreshold) =>
            m_Tree.Update(input, rebuildThreshold);

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.Update(ReadOnlySpan{T}, double)"/>
        public bool Update(NativeArray<Sphere4> input, double rebuildThreshold = FlatBvh.DefaultRebuildThreshold) =>
            m_Tree.Update(input, rebuildThreshold);

        /// <summary>Replaces the sphere of input element <paramref name="inputIndex"/>; call a refit method afterwards.</summary>
        public void Set(int inputIndex, in Sphere4 sphere) => m_Tree.Set(inputIndex, sphere);

        /// <summary>Current sphere of input element <paramref name="inputIndex"/>.</summary>
        public Sphere4 Get(int inputIndex) => m_Tree.Get(inputIndex);

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.Refit"/>
        public void Refit() => m_Tree.Refit();

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.RefitOrRebuild"/>
        public bool RefitOrRebuild(double threshold = FlatBvh.DefaultRebuildThreshold) => m_Tree.RefitOrRebuild(threshold);

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.Degradation"/>
        public double Degradation => m_Tree.Degradation;

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.SahCost"/>
        public double SahCost => m_Tree.SahCost;

        /// <inheritdoc cref="FlatBvh.QuerySphere"/>
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor =>
            m_Tree.QuerySphere(x, y, z, r, ref visitor);

        /// <inheritdoc cref="FlatBvh.QueryPoint"/>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor =>
            m_Tree.QueryPoint(x, y, z, ref visitor);

        /// <inheritdoc cref="FlatBvh{T, TOps}.Query"/>
        public void Query<TQ, TV>(ref TQ volume, ref TV visitor) where TQ : struct, IVolumeQuery<Sphere4> where TV : struct, IHitVisitor =>
            m_Tree.Query(ref volume, ref visitor);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT) => m_Tree.RayCastClosest(ray, maxT, out hitT);

        /// <inheritdoc cref="FlatBvh.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{Sphere4}, ReadOnlySpan{int}, double, double, double, double, double, double, double, out double)"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            m_Tree.RayCastClosest(ox, oy, oz, dx, dy, dz, maxT, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF, out double)"/>
        public int RayCastClosest<TF>(in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter =>
            m_Tree.RayCastClosest(ray, maxT, ref filter, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(in RayQuery ray, double maxT) => m_Tree.RayCastAny(ray, maxT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) =>
            m_Tree.RayCastAny(ox, oy, oz, dx, dy, dz, maxT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF)"/>
        public bool RayCastAny<TF>(in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter =>
            m_Tree.RayCastAny(ray, maxT, ref filter);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastClosest{TQ}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, out double)"/>
        public int CastClosest<TQ>(ref TQ cast, double maxT, out double hitT) where TQ : struct, ICastQuery<Sphere4> =>
            m_Tree.CastClosest(ref cast, maxT, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastClosest{TQ, TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, ref TF, out double)"/>
        public int CastClosest<TQ, TF>(ref TQ cast, double maxT, ref TF filter, out double hitT)
            where TQ : struct, ICastQuery<Sphere4> where TF : struct, IRayFilter =>
            m_Tree.CastClosest(ref cast, maxT, ref filter, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastAny{TQ}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double)"/>
        public bool CastAny<TQ>(ref TQ cast, double maxT) where TQ : struct, ICastQuery<Sphere4> =>
            m_Tree.CastAny(ref cast, maxT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.CastAny{TQ, TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, ref TQ, double, ref TF)"/>
        public bool CastAny<TQ, TF>(ref TQ cast, double maxT, ref TF filter)
            where TQ : struct, ICastQuery<Sphere4> where TF : struct, IRayFilter =>
            m_Tree.CastAny(ref cast, maxT, ref filter);

        /// <inheritdoc cref="FlatBvh.Nearest"/>
        public int Nearest(double x, double y, double z, out double distance) => m_Tree.Nearest(x, y, z, out distance);

        /// <inheritdoc cref="FlatBvh.ForEachOverlappingPair"/>
        public void ForEachOverlappingPair<TP>(ref TP pairs) where TP : struct, IPairVisitor => m_Tree.ForEachOverlappingPair(ref pairs);

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.Dispose()"/>
        public void Dispose() => m_Tree.Dispose();

        /// <inheritdoc cref="NativeFlatPrimitiveBvh{T, TOps}.Dispose(JobHandle)"/>
        public JobHandle Dispose(JobHandle inputDeps) => m_Tree.Dispose(inputDeps);
    }
}
