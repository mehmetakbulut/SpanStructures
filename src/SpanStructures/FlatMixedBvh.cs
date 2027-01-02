using System;

namespace SpanStructures
{
    /// <summary>
    /// A flat BVH over spheres, boxes, capsules, triangles and oriented boxes in any mix. Each type keeps its own packed
    /// array and the tree refers to a primitive by type and position, so a primitive takes the memory of its own type and a
    /// few large ones do not make the small ones larger.
    /// <para>
    /// Input is one span per type. Queries report the <see cref="PrimitiveId.Value"/> of a <see cref="PrimitiveId"/>, which
    /// holds the type and the index in that type's span. Where distances tie, the lowest value wins.
    /// </para>
    /// <para>
    /// Queries treat each primitive as a tree of its own type would. Pairs of different types overlap when they enter
    /// each other: spheres, capsules and both kinds of box are solid, a triangle has no interior, and two triangles never
    /// overlap. Touching is no overlap. An invalid primitive, such as a sphere with a NaN radius, matches nothing; use one
    /// for an unused element, so the others keep their indices.
    /// </para>
    /// Not thread-safe for writes; queries are safe to run concurrently between updates. For one type,
    /// <see cref="FlatPrimitiveBvh{T, TOps}"/> needs less memory.
    /// </summary>
    public class FlatMixedBvh
    {
        private FlatBvhNode[] _nodes = Array.Empty<FlatBvhNode>();
        private PrimitiveId[] _refs = Array.Empty<PrimitiveId>();
        private int[] _leafToInput = Array.Empty<int>();
        private int[] _inputToSlot = Array.Empty<int>();
        private int[] _slotToNode = Array.Empty<int>();
        private FlatBvhBuildItem[] _items = Array.Empty<FlatBvhBuildItem>();
        private Sphere4[] _spheres = Array.Empty<Sphere4>(), _sphereScratch = Array.Empty<Sphere4>();
        private Aabb[] _boxes = Array.Empty<Aabb>(), _boxScratch = Array.Empty<Aabb>();
        private Capsule[] _capsules = Array.Empty<Capsule>(), _capsuleScratch = Array.Empty<Capsule>();
        private Triangle[] _triangles = Array.Empty<Triangle>(), _triangleScratch = Array.Empty<Triangle>();
        private Obb[] _obbs = Array.Empty<Obb>(), _obbScratch = Array.Empty<Obb>();
        private MixedCounts _counts;
        private int _nodeCount;

        /// <summary>Maximum number of primitives per leaf, applied by the next build. Values below 1 act as 1.</summary>
        public int LeafSize { get; set; } = FlatBvh.DefaultLeafSize;
        /// <summary>Number of primitives the tree was built over, of all types.</summary>
        public int Count => _counts.Total;
        /// <summary>Number of built nodes.</summary>
        public int NodeCount => _nodeCount;
        /// <summary>Number of builds so far, including those by <see cref="Update"/> and <see cref="RefitOrRebuild"/>.</summary>
        public int Rebuilds { get; private set; }
        /// <summary>Current <see cref="FlatBvh.Degradation"/>; 1 right after Build.</summary>
        public double Degradation => FlatBvh.Degradation(Nodes);
        /// <summary>Current <see cref="FlatBvh.SahCost"/>.</summary>
        public double SahCost => FlatBvh.SahCost(Nodes);

        /// <summary>The built nodes in depth-first order.</summary>
        public ReadOnlySpan<FlatBvhNode> Nodes => new ReadOnlySpan<FlatBvhNode>(_nodes, 0, _nodeCount);
        /// <summary><see cref="PrimitiveId.Value"/> of each primitive in leaf order.</summary>
        public ReadOnlySpan<int> LeafToInput => new ReadOnlySpan<int>(_leafToInput, 0, Count);
        private ReadOnlySpan<PrimitiveId> Refs => new ReadOnlySpan<PrimitiveId>(_refs, 0, Count);

        private MixedOps<ArrayMixedStore> MixedOps => new MixedOps<ArrayMixedStore>
        {
            Store = new ArrayMixedStore { Spheres = _spheres, Boxes = _boxes, Capsules = _capsules, Triangles = _triangles, Obbs = _obbs }
        };

        private MixedFlatData Data => new MixedFlatData
        {
            Counts = _counts, Nodes = _nodes.AsSpan(0, _nodeCount), Refs = _refs, LeafToInput = _leafToInput, InputToSlot = _inputToSlot, SlotToNode = _slotToNode,
            Spheres = _spheres, Boxes = _boxes, Capsules = _capsules, Triangles = _triangles, Obbs = _obbs,
        };

        /// <summary>Number of primitives of one type the tree was built over.</summary>
        public int CountOf(PrimitiveType type) => _counts[type];

        /// <summary>
        /// Builds over the given primitives; leave out the types the scene does not have, as in
        /// <c>Build(spheres, capsules: capsules)</c>. Throws <see cref="ArgumentException"/> for more than
        /// <see cref="PrimitiveId.MaxCountPerType"/> of one type or <see cref="FlatBvh.MaxCount"/> in all. Keeps the scratch
        /// memory, 80 bytes per primitive, for the next build.
        /// </summary>
        public void Build(ReadOnlySpan<Sphere4> spheres = default, ReadOnlySpan<Aabb> boxes = default, ReadOnlySpan<Capsule> capsules = default,
                          ReadOnlySpan<Triangle> triangles = default, ReadOnlySpan<Obb> obbs = default)
        {
            Build(new MixedInput { Spheres = spheres, Boxes = boxes, Capsules = capsules, Triangles = triangles, Obbs = obbs });
        }

        private void Build(in MixedInput input)
        {
            MixedCounts counts = input.Counts;
            if (!counts.Fits) throw new ArgumentException($"At most {PrimitiveId.MaxCountPerType} primitives of one type and {FlatBvh.MaxCount} in all.");
            int n = counts.Total;
            if (_refs.Length < n)
            {
                int c = System.Math.Max(n, _refs.Length * 2);
                _refs = new PrimitiveId[c];
                _leafToInput = new int[c];
                _inputToSlot = new int[c];
                _slotToNode = new int[c];
                _items = new FlatBvhBuildItem[c];
            }
            int maxNodes = FlatBvh.MaxNodes(n);
            if (_nodes.Length < maxNodes) _nodes = new FlatBvhNode[System.Math.Max(maxNodes, _nodes.Length * 2)];
            Fit(ref _spheres, counts.Spheres);
            Fit(ref _boxes, counts.Boxes);
            Fit(ref _capsules, counts.Capsules);
            Fit(ref _triangles, counts.Triangles);
            Fit(ref _obbs, counts.Obbs);
            _counts = counts;
            _nodeCount = _nodes.Length;
            _nodeCount = Data.Build(input, _items, LeafSize);
            Rebuilds++;
        }

        private static void Fit<T>(ref T[] array, int count)
        {
            if (array.Length < count) array = new T[System.Math.Max(count, array.Length * 2)];
        }

        private int SlotOf(PrimitiveType type, int index)
        {
            if ((uint)index >= (uint)_counts[type]) throw new ArgumentOutOfRangeException(nameof(index));
            return _inputToSlot[_counts.Offset(type) + index];
        }

        /// <summary>Replaces the <see cref="Sphere4"/> with input index <paramref name="index"/>; call a refit method afterwards.</summary>
        public void Set(int index, in Sphere4 sphere) => _spheres[SlotOf(PrimitiveType.Sphere, index)] = sphere;

        /// <summary>Replaces the <see cref="Aabb"/> with input index <paramref name="index"/>; call a refit method afterwards.</summary>
        public void Set(int index, in Aabb box) => _boxes[SlotOf(PrimitiveType.Aabb, index)] = box;

        /// <summary>Replaces the <see cref="Capsule"/> with input index <paramref name="index"/>; call a refit method afterwards.</summary>
        public void Set(int index, in Capsule capsule) => _capsules[SlotOf(PrimitiveType.Capsule, index)] = capsule;

        /// <summary>Replaces the <see cref="Triangle"/> with input index <paramref name="index"/>; call a refit method afterwards.</summary>
        public void Set(int index, in Triangle triangle) => _triangles[SlotOf(PrimitiveType.Triangle, index)] = triangle;

        /// <summary>Replaces the <see cref="Obb"/> with input index <paramref name="index"/>; call a refit method afterwards.</summary>
        public void Set(int index, in Obb obb) => _obbs[SlotOf(PrimitiveType.Obb, index)] = obb;

        /// <summary>The <see cref="Sphere4"/> with input index <paramref name="index"/>.</summary>
        public Sphere4 GetSphere(int index) => _spheres[SlotOf(PrimitiveType.Sphere, index)];

        /// <summary>The <see cref="Aabb"/> with input index <paramref name="index"/>.</summary>
        public Aabb GetAabb(int index) => _boxes[SlotOf(PrimitiveType.Aabb, index)];

        /// <summary>The <see cref="Capsule"/> with input index <paramref name="index"/>.</summary>
        public Capsule GetCapsule(int index) => _capsules[SlotOf(PrimitiveType.Capsule, index)];

        /// <summary>The <see cref="Triangle"/> with input index <paramref name="index"/>.</summary>
        public Triangle GetTriangle(int index) => _triangles[SlotOf(PrimitiveType.Triangle, index)];

        /// <summary>The <see cref="Obb"/> with input index <paramref name="index"/>.</summary>
        public Obb GetObb(int index) => _obbs[SlotOf(PrimitiveType.Obb, index)];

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
            if (input.Counts.SameAs(_counts))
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
        /// <paramref name="threshold"/>. Returns true if it rebuilt.
        /// </summary>
        public bool RefitOrRebuild(double threshold = FlatBvh.DefaultRebuildThreshold)
        {
            Refit();
            if (Count == 0 || Degradation <= threshold) return false;
            Fit(ref _sphereScratch, _counts.Spheres);
            Fit(ref _boxScratch, _counts.Boxes);
            Fit(ref _capsuleScratch, _counts.Capsules);
            Fit(ref _triangleScratch, _counts.Triangles);
            Fit(ref _obbScratch, _counts.Obbs);
            MixedFlatData data = Data;
            data.Load<Sphere4>(_spheres, PrimitiveType.Sphere, _sphereScratch);
            data.Load<Aabb>(_boxes, PrimitiveType.Aabb, _boxScratch);
            data.Load<Capsule>(_capsules, PrimitiveType.Capsule, _capsuleScratch);
            data.Load<Triangle>(_triangles, PrimitiveType.Triangle, _triangleScratch);
            data.Load<Obb>(_obbs, PrimitiveType.Obb, _obbScratch);
            Build(new MixedInput
            {
                Spheres = _sphereScratch.AsSpan(0, _counts.Spheres), Boxes = _boxScratch.AsSpan(0, _counts.Boxes), Capsules = _capsuleScratch.AsSpan(0, _counts.Capsules),
                Triangles = _triangleScratch.AsSpan(0, _counts.Triangles), Obbs = _obbScratch.AsSpan(0, _counts.Obbs),
            });
            return true;
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.QuerySphere"/>
        public void QuerySphere<TV>(double x, double y, double z, double r, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = MixedOps;
            FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.QuerySphere(Nodes, Refs, LeafToInput, x, y, z, r, ref ops, ref visitor);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.QueryPoint"/>
        public void QueryPoint<TV>(double x, double y, double z, ref TV visitor) where TV : struct, IHitVisitor
        {
            var ops = MixedOps;
            FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.QueryPoint(Nodes, Refs, LeafToInput, x, y, z, ref ops, ref visitor);
        }

        /// <summary>Visits the <see cref="PrimitiveId"/> value of every primitive that overlaps <paramref name="volume"/>, such as a <see cref="FrustumVolume"/>.</summary>
        public void Query<TQ, TV>(ref TQ volume, ref TV visitor) where TQ : struct, IMixedVolumeQuery where TV : struct, IHitVisitor
        {
            var mixed = new MixedVolume<TQ, ArrayMixedStore> { Volume = volume, Store = MixedOps.Store };
            FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.Query(Nodes, Refs, LeafToInput, ref mixed, ref visitor);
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
            var volume = new MixedPrimitiveVolume<T, TPairs, ArrayMixedStore> { Primitive = primitive, Ops = MixedOps };
            FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.Query(Nodes, Refs, LeafToInput, ref volume, ref visitor);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(in RayQuery ray, double maxT, out double hitT)
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.RayCastClosest(Nodes, Refs, LeafToInput, ray, maxT, ref ops, out hitT);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, out double)"/>
        public int RayCastClosest(double ox, double oy, double oz, double dx, double dy, double dz, double maxT, out double hitT) =>
            RayCastClosest(new RayQuery(ox, oy, oz, dx, dy, dz), maxT, out hitT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastClosest{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF, out double)"/>
        public int RayCastClosest<TF>(in RayQuery ray, double maxT, ref TF filter, out double hitT) where TF : struct, IRayFilter
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.RayCastClosest(Nodes, Refs, LeafToInput, ray, maxT, ref ops, ref filter, out hitT);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(in RayQuery ray, double maxT)
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.RayCastAny(Nodes, Refs, LeafToInput, ray, maxT, ref ops);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps)"/>
        public bool RayCastAny(double ox, double oy, double oz, double dx, double dy, double dz, double maxT) =>
            RayCastAny(new RayQuery(ox, oy, oz, dx, dy, dz), maxT);

        /// <inheritdoc cref="FlatBvh{T, TOps}.RayCastAny{TF}(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, in RayQuery, double, ref TOps, ref TF)"/>
        public bool RayCastAny<TF>(in RayQuery ray, double maxT, ref TF filter) where TF : struct, IRayFilter
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.RayCastAny(Nodes, Refs, LeafToInput, ray, maxT, ref ops, ref filter);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.Nearest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, ref TOps, out double)"/>
        public int Nearest(double x, double y, double z, out double distance)
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.Nearest(Nodes, Refs, LeafToInput, x, y, z, ref ops, out distance);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.Nearest(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, double, ref TOps, out double)"/>
        public int Nearest(double x, double y, double z, double maxDistance, out double distance)
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.Nearest(Nodes, Refs, LeafToInput, x, y, z, maxDistance, ref ops, out distance);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.NearestK(ReadOnlySpan{FlatBvhNode}, ReadOnlySpan{T}, ReadOnlySpan{int}, double, double, double, Span{BvhHit}, double, ref TOps)"/>
        public int NearestK(double x, double y, double z, Span<BvhHit> hits, double maxDistance = double.PositiveInfinity)
        {
            var ops = MixedOps;
            return FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.NearestK(Nodes, Refs, LeafToInput, x, y, z, hits, maxDistance, ref ops);
        }

        /// <inheritdoc cref="FlatBvh{T, TOps}.ForEachOverlappingPair"/>
        public void ForEachOverlappingPair<TP>(ref TP pairs) where TP : struct, IPairVisitor
        {
            var ops = MixedOps;
            FlatBvh<PrimitiveId, MixedOps<ArrayMixedStore>>.ForEachOverlappingPair(Nodes, Refs, LeafToInput, ref ops, ref pairs);
        }
    }
}
