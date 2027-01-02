using System;
using System.Diagnostics;
using Unity.Collections;
using Unity.Jobs;

namespace SpanStructures
{
    /// <summary>
    /// Native owner of a flat BVH over primitives of any mix of types: the Unity counterpart of <see cref="FlatMixedBvh"/>,
    /// with the same results. Every method runs on the main thread and inside Burst jobs.
    /// <para>
    /// Pass the tree to a job as a field: with <c>[ReadOnly]</c> for queries, so several query jobs can run at once, and
    /// without it for the methods that build, set or refit.
    /// </para>
    /// </summary>
    public struct NativeFlatMixedBvh : INativeDisposable
    {
        private NativeList<FlatBvhNode> m_Nodes;
        private NativeList<PrimitiveId> m_Refs;
        private NativeList<int> m_LeafToInput;
        private NativeList<int> m_InputToSlot;
        private NativeList<int> m_SlotToNode;
        private NativeList<Sphere4> m_Spheres;
        private NativeList<Aabb> m_Boxes;
        private NativeList<Capsule> m_Capsules;
        private NativeList<Triangle> m_Triangles;
        private NativeList<Obb> m_Obbs;
        private NativeReference<int> m_Rebuilds;
        private readonly int m_LeafSize;

        /// <param name="initialCapacity">Number of primitives, of all types, to reserve tree storage for. The lists grow on demand, and those of the types always start empty.</param>
        /// <param name="allocator">Allocator of the lists and the build counter.</param>
        /// <param name="leafSize">Maximum number of primitives per leaf.</param>
        public NativeFlatMixedBvh(int initialCapacity, AllocatorManager.AllocatorHandle allocator, int leafSize = FlatBvh.DefaultLeafSize)
        {
            if (initialCapacity < 1) initialCapacity = 1;
            if (initialCapacity > FlatBvh.MaxCount) initialCapacity = FlatBvh.MaxCount;
            m_Nodes = new NativeList<FlatBvhNode>(FlatBvh.MaxNodes(initialCapacity), allocator);
            m_Refs = new NativeList<PrimitiveId>(initialCapacity, allocator);
            m_LeafToInput = new NativeList<int>(initialCapacity, allocator);
            m_InputToSlot = new NativeList<int>(initialCapacity, allocator);
            m_SlotToNode = new NativeList<int>(initialCapacity, allocator);
            m_Spheres = new NativeList<Sphere4>(1, allocator);
            m_Boxes = new NativeList<Aabb>(1, allocator);
            m_Capsules = new NativeList<Capsule>(1, allocator);
            m_Triangles = new NativeList<Triangle>(1, allocator);
            m_Obbs = new NativeList<Obb>(1, allocator);
            m_Rebuilds = new NativeReference<int>(allocator);
            m_LeafSize = leafSize < 1 ? 1 : leafSize;
        }

        /// <summary>True from construction until the tree is disposed.</summary>
        public bool IsCreated => m_Nodes.IsCreated;
        /// <summary>Maximum number of primitives per leaf.</summary>
        public int LeafSize => m_LeafSize;
        /// <summary>Number of primitives the tree was built over, of all types.</summary>
        public int Count => m_Refs.Length;
        /// <summary>Number of built nodes.</summary>
        public int NodeCount => m_Nodes.Length;
        /// <summary>Number of builds so far, including those by <see cref="Update"/> and <see cref="RefitOrRebuild"/>.</summary>
        public int Rebuilds => m_Rebuilds.Value;
        /// <summary>Current <see cref="FlatBvh.Degradation"/>; 1 right after a build.</summary>
        public double Degradation => FlatBvh.Degradation(NodeSpan);
        /// <summary>Current <see cref="FlatBvh.SahCost"/>.</summary>
        public double SahCost => FlatBvh.SahCost(NodeSpan);

        /// <summary>The built nodes in depth-first order.</summary>
        public NativeArray<FlatBvhNode>.ReadOnly Nodes => m_Nodes.AsArray().AsReadOnly();
        /// <summary><see cref="PrimitiveId.Value"/> of each primitive in leaf order.</summary>
        public NativeArray<int>.ReadOnly LeafToInput => m_LeafToInput.AsArray().AsReadOnly();

        private ReadOnlySpan<FlatBvhNode> NodeSpan => m_Nodes.AsArray().AsReadOnlySpan();
        private ReadOnlySpan<PrimitiveId> RefSpan => m_Refs.AsArray().AsReadOnlySpan();
        private ReadOnlySpan<int> LeafToInputSpan => m_LeafToInput.AsArray().AsReadOnlySpan();

        private MixedCounts Counts => new MixedCounts
        {
            Spheres = m_Spheres.Length, Boxes = m_Boxes.Length, Capsules = m_Capsules.Length, Triangles = m_Triangles.Length, Obbs = m_Obbs.Length
        };

        private MixedOps<NativeMixedStore> MixedOps => new MixedOps<NativeMixedStore>
        {
            Store = new NativeMixedStore
            {
                Spheres = m_Spheres.AsArray(), Boxes = m_Boxes.AsArray(), Capsules = m_Capsules.AsArray(), Triangles = m_Triangles.AsArray(), Obbs = m_Obbs.AsArray()
            }
        };

        private MixedFlatData Data => new MixedFlatData
        {
            Counts = Counts, Nodes = m_Nodes.AsArray().AsSpan(), Refs = m_Refs.AsArray().AsSpan(), LeafToInput = m_LeafToInput.AsArray().AsSpan(),
            InputToSlot = m_InputToSlot.AsArray().AsSpan(), SlotToNode = m_SlotToNode.AsArray().AsSpan(),
            Spheres = m_Spheres.AsArray().AsSpan(), Boxes = m_Boxes.AsArray().AsSpan(), Capsules = m_Capsules.AsArray().AsSpan(),
            Triangles = m_Triangles.AsArray().AsSpan(), Obbs = m_Obbs.AsArray().AsSpan(),
        };

        /// <summary>Number of primitives of one type the tree was built over.</summary>
        public int CountOf(PrimitiveType type) => Counts[type];

        /// <summary>
        /// Builds over the given primitives; leave out the types the scene does not have. Takes spans, so pass a NativeArray
        /// as <c>array.AsReadOnlySpan()</c>. For more than <see cref="PrimitiveId.MaxCountPerType"/> of one type or
        /// <see cref="FlatBvh.MaxCount"/> in all, throws while Unity's collection checks are on and leaves the tree empty
        /// while they are off. Allocates 80 bytes per primitive with Allocator.Temp while it builds.
        /// </summary>
        public void Build(ReadOnlySpan<Sphere4> spheres = default, ReadOnlySpan<Aabb> boxes = default, ReadOnlySpan<Capsule> capsules = default,
                          ReadOnlySpan<Triangle> triangles = default, ReadOnlySpan<Obb> obbs = default)
        {
            Build(new MixedInput { Spheres = spheres, Boxes = boxes, Capsules = capsules, Triangles = triangles, Obbs = obbs });
        }

        private void Build(MixedInput input)
        {
            MixedCounts counts = input.Counts;
            CheckCounts(counts);
            if (!counts.Fits) { input = default; counts = default; }
            int n = counts.Total;
            m_Nodes.ResizeUninitialized(FlatBvh.MaxNodes(n));
            m_Refs.ResizeUninitialized(n);
            m_LeafToInput.ResizeUninitialized(n);
            m_InputToSlot.ResizeUninitialized(n);
            m_SlotToNode.ResizeUninitialized(n);
            m_Spheres.ResizeUninitialized(counts.Spheres);
            m_Boxes.ResizeUninitialized(counts.Boxes);
            m_Capsules.ResizeUninitialized(counts.Capsules);
            m_Triangles.ResizeUninitialized(counts.Triangles);
            m_Obbs.ResizeUninitialized(counts.Obbs);
            var items = new NativeArray<FlatBvhBuildItem>(n, Allocator.Temp, NativeArrayOptions.UninitializedMemory);
            int nodeCount = Data.Build(input, items.AsSpan(), m_LeafSize);
            items.Dispose();
            m_Nodes.ResizeUninitialized(nodeCount);
            m_Rebuilds.Value++;
        }

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private static void CheckCounts(in MixedCounts counts)
        {
            if (!counts.Fits) throw new ArgumentException("Input is longer than PrimitiveId.MaxCountPerType for one type or FlatBvh.MaxCount in all.");
        }

        private int SlotOf(PrimitiveType type, int index)
        {
            MixedCounts counts = Counts;
            CheckIndex(counts[type], index);
            return m_InputToSlot[counts.Offset(type) + index];
        }

        [Conditional("ENABLE_UNITY_COLLECTIONS_CHECKS"), Conditional("UNITY_DOTS_DEBUG")]
        private static void CheckIndex(int count, int index)
        {
            if ((uint)index >= (uint)count) throw new ArgumentOutOfRangeException(nameof(index), "Input index is out of range of the built input.");
        }

        /// <summary>Replaces the <see cref="Sphere4"/> with input index <paramref name="index"/>; call a refit method afterwards.</summary>
        public void Set(int index, in Sphere4 sphere) => m_Spheres[SlotOf(PrimitiveType.Sphere, index)] = sphere;

        /// <summary>Replaces the <see cref="Aabb"/> with input index <paramref name="index"/>; call a refit method afterwards.</summary>
        public void Set(int index, in Aabb box) => m_Boxes[SlotOf(PrimitiveType.Aabb, index)] = box;

        /// <summary>Replaces the <see cref="Capsule"/> with input index <paramref name="index"/>; call a refit method afterwards.</summary>
        public void Set(int index, in Capsule capsule) => m_Capsules[SlotOf(PrimitiveType.Capsule, index)] = capsule;

        /// <summary>Replaces the <see cref="Triangle"/> with input index <paramref name="index"/>; call a refit method afterwards.</summary>
        public void Set(int index, in Triangle triangle) => m_Triangles[SlotOf(PrimitiveType.Triangle, index)] = triangle;

        /// <summary>Replaces the <see cref="Obb"/> with input index <paramref name="index"/>; call a refit method afterwards.</summary>
        public void Set(int index, in Obb obb) => m_Obbs[SlotOf(PrimitiveType.Obb, index)] = obb;

        /// <summary>The <see cref="Sphere4"/> with input index <paramref name="index"/>.</summary>
        public Sphere4 GetSphere(int index) => m_Spheres[SlotOf(PrimitiveType.Sphere, index)];

        /// <summary>The <see cref="Aabb"/> with input index <paramref name="index"/>.</summary>
        public Aabb GetAabb(int index) => m_Boxes[SlotOf(PrimitiveType.Aabb, index)];

        /// <summary>The <see cref="Capsule"/> with input index <paramref name="index"/>.</summary>
        public Capsule GetCapsule(int index) => m_Capsules[SlotOf(PrimitiveType.Capsule, index)];

        /// <summary>The <see cref="Triangle"/> with input index <paramref name="index"/>.</summary>
        public Triangle GetTriangle(int index) => m_Triangles[SlotOf(PrimitiveType.Triangle, index)];

        /// <summary>The <see cref="Obb"/> with input index <paramref name="index"/>.</summary>
        public Obb GetObb(int index) => m_Obbs[SlotOf(PrimitiveType.Obb, index)];

        /// <summary>
        /// Replaces every primitive and refits. Rebuilds if the number of primitives of a type changed, or if
        /// <see cref="FlatBvh.Degradation"/> exceeds <paramref name="rebuildThreshold"/> after the refit. Returns true if it
        /// rebuilt.
        /// </summary>
        public bool Update(ReadOnlySpan<Sphere4> spheres = default, ReadOnlySpan<Aabb> boxes = default, ReadOnlySpan<Capsule> capsules = default,
                           ReadOnlySpan<Triangle> triangles = default, ReadOnlySpan<Obb> obbs = default,
                           double rebuildThreshold = FlatBvh.DefaultRebuildThreshold)
        {
            var input = new MixedInput { Spheres = spheres, Boxes = boxes, Capsules = capsules, Triangles = triangles, Obbs = obbs };
            if (input.Counts.SameAs(Counts))
            {
                Data.Store(input);
                Refit();
                if (Count == 0 || Degradation <= rebuildThreshold) return false;
            }
            Build(input);
            return true;
        }

        /// <summary>Recomputes every box after the <c>Set</c> methods, keeping the tree's shape.</summary>
        public void Refit() => Data.Refit();

        /// <summary>
        /// Refits, then rebuilds from the current primitives if <see cref="FlatBvh.Degradation"/> exceeds
        /// <paramref name="threshold"/>. Returns true if it rebuilt. Rebuilding allocates a temporary copy with Allocator.Temp.
        /// </summary>
        public bool RefitOrRebuild(double threshold = FlatBvh.DefaultRebuildThreshold)
        {
            Refit();
            if (Count == 0 || Degradation <= threshold) return false;
            NativeArray<Sphere4> spheres = InInputOrder(m_Spheres, PrimitiveType.Sphere);
            NativeArray<Aabb> boxes = InInputOrder(m_Boxes, PrimitiveType.Aabb);
            NativeArray<Capsule> capsules = InInputOrder(m_Capsules, PrimitiveType.Capsule);
            NativeArray<Triangle> triangles = InInputOrder(m_Triangles, PrimitiveType.Triangle);
            NativeArray<Obb> obbs = InInputOrder(m_Obbs, PrimitiveType.Obb);
            Build(spheres.AsReadOnlySpan(), boxes.AsReadOnlySpan(), capsules.AsReadOnlySpan(), triangles.AsReadOnlySpan(), obbs.AsReadOnlySpan());
            spheres.Dispose();
            boxes.Dispose();
            capsules.Dispose();
            triangles.Dispose();
            obbs.Dispose();
            return true;
        }

        private NativeArray<T> InInputOrder<T>(NativeList<T> prims, PrimitiveType type) where T : unmanaged
        {
            var input = new NativeArray<T>(prims.Length, Allocator.Temp, NativeArrayOptions.UninitializedMemory);
            Data.Load(prims.AsArray().AsReadOnlySpan(), type, input.AsSpan());
            return input;
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.QuerySphere"/>
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = MixedOps;
            FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.QuerySphere(NodeSpan, RefSpan, LeafToInputSpan, x, y, z, r, ref ops, ref visitor);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.QueryPoint"/>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = MixedOps;
            FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.QueryPoint(NodeSpan, RefSpan, LeafToInputSpan, x, y, z, ref ops, ref visitor);
        }

        /// <summary>Visits the <see cref="PrimitiveId"/> value of every primitive that overlaps <paramref name="volume"/>, such as a <see cref="FrustumVolume"/>.</summary>
        public void Query<TQ, TV>(ref TQ volume, ref TV visitor) where TQ : struct, IMixedVolumeQuery where TV : struct, IHitVisitor
        {
            var mixed = new MixedVolume<TQ, NativeMixedStore> { Volume = volume, Store = MixedOps.Store };
            FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.Query(NodeSpan, RefSpan, LeafToInputSpan, ref mixed, ref visitor);
            volume = mixed.Volume;
        }

        /// <summary>
        /// Visits the <see cref="PrimitiveId"/> value of every primitive that overlaps <paramref name="sphere"/>, by the pair tests of
        /// <see cref="ForEachOverlappingPair"/>: touching is no overlap, and an invalid sphere matches nothing.
        /// </summary>
        public void QueryOverlaps<TV>(in Sphere4 sphere, ref TV visitor) where TV : struct, IHitVisitor => QueryPrimitive<Sphere4, MixedPairs, TV>(sphere, ref visitor);

        /// <summary>
        /// Visits the <see cref="PrimitiveId"/> value of every primitive that overlaps <paramref name="box"/>, by the pair tests of
        /// <see cref="ForEachOverlappingPair"/>: touching is no overlap, and an invalid box matches nothing.
        /// </summary>
        public void QueryOverlaps<TV>(in Aabb box, ref TV visitor) where TV : struct, IHitVisitor => QueryPrimitive<Aabb, MixedPairs, TV>(box, ref visitor);

        /// <summary>
        /// Visits the <see cref="PrimitiveId"/> value of every primitive that overlaps <paramref name="capsule"/>, by the pair tests of
        /// <see cref="ForEachOverlappingPair"/>: touching is no overlap, and an invalid capsule matches nothing.
        /// </summary>
        public void QueryOverlaps<TV>(in Capsule capsule, ref TV visitor) where TV : struct, IHitVisitor => QueryPrimitive<Capsule, MixedPairs, TV>(capsule, ref visitor);

        /// <summary>
        /// Visits the <see cref="PrimitiveId"/> value of every primitive that overlaps <paramref name="triangle"/>, by the pair tests of
        /// <see cref="ForEachOverlappingPair"/>: touching is no overlap, and an invalid triangle matches nothing. A triangle overlaps no other triangle.
        /// </summary>
        public void QueryOverlaps<TV>(in Triangle triangle, ref TV visitor) where TV : struct, IHitVisitor => QueryPrimitive<Triangle, MixedPairs, TV>(triangle, ref visitor);

        /// <summary>
        /// Visits the <see cref="PrimitiveId"/> value of every primitive that overlaps <paramref name="obb"/>, by the pair tests of
        /// <see cref="ForEachOverlappingPair"/>: touching is no overlap, and an invalid box matches nothing.
        /// </summary>
        public void QueryOverlaps<TV>(in Obb obb, ref TV visitor) where TV : struct, IHitVisitor => QueryPrimitive<Obb, MixedPairs, TV>(obb, ref visitor);

        private void QueryPrimitive<T, TPairs, TV>(in T primitive, ref TV visitor) where TPairs : struct, IPairTests<T> where TV : struct, IHitVisitor
        {
            var volume = new MixedPrimitiveVolume<T, TPairs, NativeMixedStore> { Primitive = primitive, Ops = MixedOps };
            FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.Query(NodeSpan, RefSpan, LeafToInputSpan, ref volume, ref visitor);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT)
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.RayCastClosest(NodeSpan, RefSpan, LeafToInputSpan, ray, maxT, ref ops, out hitT);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            RayCastClosest(new RayQuery(ox, oy, oz, dx, dy, dz), maxT, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF, out double)"/>
        public int RayCastClosest<TF>(in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.RayCastClosest(NodeSpan, RefSpan, LeafToInputSpan, ray, maxT, ref ops, ref filter, out hitT);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(in RayQuery ray, double maxT)
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.RayCastAny(NodeSpan, RefSpan, LeafToInputSpan, ray, maxT, ref ops);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) =>
            RayCastAny(new RayQuery(ox, oy, oz, dx, dy, dz), maxT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF)"/>
        public bool RayCastAny<TF>(in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.RayCastAny(NodeSpan, RefSpan, LeafToInputSpan, ray, maxT, ref ops, ref filter);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.Nearest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, ref TOps, out double)"/>
        public int Nearest(double x, double y, double z, out double distance)
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.Nearest(NodeSpan, RefSpan, LeafToInputSpan, x, y, z, ref ops, out distance);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.Nearest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, double, ref TOps, out double)"/>
        public int Nearest(double x, double y, double z, double maxDistance, out double distance)
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.Nearest(NodeSpan, RefSpan, LeafToInputSpan, x, y, z, maxDistance, ref ops, out distance);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.NearestK(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, Span{BvhHit}, double, ref TOps)"/>
        public int NearestK(double x, double y, double z, Span<BvhHit> hits, double maxDistance = double.PositiveInfinity)
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.NearestK(NodeSpan, RefSpan, LeafToInputSpan, x, y, z, hits, maxDistance, ref ops);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.ForEachOverlappingPair"/>
        public void ForEachOverlappingPair<TP>(ref TP pairs) where TP : struct, IPairVisitor
        {
            var ops = MixedOps;
            FlatBvh<PrimitiveId, MixedOps<NativeMixedStore>>.ForEachOverlappingPair(NodeSpan, RefSpan, LeafToInputSpan, ref ops, ref pairs);
        }

        /// <summary>Frees the lists and the build counter.</summary>
        public void Dispose()
        {
            m_Nodes.Dispose();
            m_Refs.Dispose();
            m_LeafToInput.Dispose();
            m_InputToSlot.Dispose();
            m_SlotToNode.Dispose();
            m_Spheres.Dispose();
            m_Boxes.Dispose();
            m_Capsules.Dispose();
            m_Triangles.Dispose();
            m_Obbs.Dispose();
            m_Rebuilds.Dispose();
        }

        /// <summary>
        /// Schedules freeing the lists and the build counter after <paramref name="inputDeps"/> and returns the handle of
        /// that work.
        /// </summary>
        public JobHandle Dispose(JobHandle inputDeps)
        {
            JobHandle tree = JobHandle.CombineDependencies(
                JobHandle.CombineDependencies(m_Nodes.Dispose(inputDeps), m_Refs.Dispose(inputDeps), m_LeafToInput.Dispose(inputDeps)),
                JobHandle.CombineDependencies(m_InputToSlot.Dispose(inputDeps), m_SlotToNode.Dispose(inputDeps), m_Rebuilds.Dispose(inputDeps)));
            JobHandle prims = JobHandle.CombineDependencies(
                JobHandle.CombineDependencies(m_Spheres.Dispose(inputDeps), m_Boxes.Dispose(inputDeps), m_Capsules.Dispose(inputDeps)),
                m_Triangles.Dispose(inputDeps), m_Obbs.Dispose(inputDeps));
            return JobHandle.CombineDependencies(tree, prims);
        }
    }

    /// <summary><see cref="IMixedStore"/> over native arrays.</summary>
    internal struct NativeMixedStore : IMixedStore
    {
        public NativeArray<Sphere4> Spheres;
        public NativeArray<Aabb> Boxes;
        public NativeArray<Capsule> Capsules;
        public NativeArray<Triangle> Triangles;
        public NativeArray<Obb> Obbs;

        public ref readonly Sphere4 Sphere(int index) => ref Spheres.AsReadOnlySpan()[index];
        public ref readonly Aabb Aabb(int index) => ref Boxes.AsReadOnlySpan()[index];
        public ref readonly Capsule Capsule(int index) => ref Capsules.AsReadOnlySpan()[index];
        public ref readonly Triangle Triangle(int index) => ref Triangles.AsReadOnlySpan()[index];
        public ref readonly Obb Obb(int index) => ref Obbs.AsReadOnlySpan()[index];
    }
}
