using System;

namespace SpanStructures
{
    /// <summary>The input of a <see cref="FlatMixedBvh"/>.</summary>
    internal ref struct MixedInput
    {
        public ReadOnlySpan<Sphere4> Spheres;
        public ReadOnlySpan<Aabb> Boxes;
        public ReadOnlySpan<Capsule> Capsules;
        public ReadOnlySpan<Triangle> Triangles;
        public ReadOnlySpan<Obb> Obbs;

        public MixedCounts Counts => new MixedCounts
        {
            Spheres = Spheres.Length, Boxes = Boxes.Length, Capsules = Capsules.Length, Triangles = Triangles.Length, Obbs = Obbs.Length
        };
    }

    /// <summary>How many primitives there are of each type.</summary>
    internal struct MixedCounts
    {
        public int Spheres, Boxes, Capsules, Triangles, Obbs;

        public int Total => Spheres + Boxes + Capsules + Triangles + Obbs;

        public bool Fits =>
            Spheres <= PrimitiveId.MaxCountPerType && Boxes <= PrimitiveId.MaxCountPerType && Capsules <= PrimitiveId.MaxCountPerType &&
            Triangles <= PrimitiveId.MaxCountPerType && Obbs <= PrimitiveId.MaxCountPerType &&
            (long)Spheres + Boxes + Capsules + Triangles + Obbs <= FlatBvh.MaxCount;

        public int this[PrimitiveType type]
        {
            get
            {
                switch (type)
                {
                    case PrimitiveType.Sphere: return Spheres;
                    case PrimitiveType.Aabb: return Boxes;
                    case PrimitiveType.Capsule: return Capsules;
                    case PrimitiveType.Triangle: return Triangles;
                    case PrimitiveType.Obb: return Obbs;
                    default: return 0;
                }
            }
        }

        /// <summary>Number of primitives of the types before <paramref name="type"/>.</summary>
        public int Offset(PrimitiveType type)
        {
            int offset = 0;
            if (type > PrimitiveType.Sphere) offset += Spheres;
            if (type > PrimitiveType.Aabb) offset += Boxes;
            if (type > PrimitiveType.Capsule) offset += Capsules;
            if (type > PrimitiveType.Triangle) offset += Triangles;
            return offset;
        }

        public bool SameAs(in MixedCounts o) =>
            Spheres == o.Spheres && Boxes == o.Boxes && Capsules == o.Capsules && Triangles == o.Triangles && Obbs == o.Obbs;
    }

    /// <summary>
    /// The storage of a <see cref="FlatMixedBvh"/>, and the work that is the same for arrays and native lists. Each type's
    /// primitives are packed in leaf order, so a leaf reads neighbours in each array. The maps hold the types one after
    /// another, each at its <see cref="MixedCounts.Offset"/>.
    /// </summary>
    internal ref struct MixedFlatData
    {
        public MixedCounts Counts;
        /// <summary>In <see cref="Build"/>, room for the nodes; afterwards exactly the built nodes.</summary>
        public Span<FlatBvhNode> Nodes;
        /// <summary>By position in the leaves: type and slot of the primitive.</summary>
        public Span<PrimitiveId> Refs;
        /// <summary>By position in the leaves: the <see cref="PrimitiveId.Value"/> queries report.</summary>
        public Span<int> LeafToInput;
        /// <summary>By input index: slot in the array of the type.</summary>
        public Span<int> InputToSlot;
        /// <summary>By slot: index of the leaf node that holds it.</summary>
        public Span<int> SlotToNode;
        public Span<Sphere4> Spheres;
        public Span<Aabb> Boxes;
        public Span<Capsule> Capsules;
        public Span<Triangle> Triangles;
        public Span<Obb> Obbs;

        /// <summary>Builds everything from <paramref name="input"/> and returns the node count.</summary>
        public int Build(in MixedInput input, Span<FlatBvhBuildItem> items, int leafSize)
        {
            int n = Counts.Total;
            if (n == 0) return 0;
            items = items.Slice(0, n);
            AddItems<Sphere4, SphereOps>(input.Spheres, PrimitiveType.Sphere, items);
            AddItems<Aabb, AabbOps>(input.Boxes, PrimitiveType.Aabb, items);
            AddItems<Capsule, CapsuleOps>(input.Capsules, PrimitiveType.Capsule, items);
            AddItems<Triangle, TriangleOps>(input.Triangles, PrimitiveType.Triangle, items);
            AddItems<Obb, ObbOps>(input.Obbs, PrimitiveType.Obb, items);
            int nodeCount = FlatBvh.BuildNodes(items, Nodes, leafSize < 1 ? 1 : leafSize);

            Span<int> offset = stackalloc int[5];
            Span<int> used = stackalloc int[5];
            for (int t = 0; t < 5; t++) { offset[t] = Counts.Offset((PrimitiveType)t); used[t] = 0; }
            for (int node = 0; node < nodeCount; node++)
                for (int k = Nodes[node].Start, end = k + Nodes[node].Count; k < end; k++)
                {
                    var id = new PrimitiveId(items[k].Index);
                    int t = (int)id.Type, slot = used[t]++;
                    LeafToInput[k] = id.Value;
                    Refs[k] = new PrimitiveId(id.Type, slot);
                    InputToSlot[offset[t] + id.Index] = slot;
                    SlotToNode[offset[t] + slot] = node;
                }
            Store(input);
            return nodeCount;
        }

        private void AddItems<T, TOps>(ReadOnlySpan<T> input, PrimitiveType type, Span<FlatBvhBuildItem> items) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var ops = new TOps();
            items = items.Slice(Counts.Offset(type), input.Length);
            for (int i = 0; i < input.Length; i++)
            {
                ref var item = ref items[i];
                item.Box = Box3.Empty;
                ops.Grow(input[i], ref item.Box);
                ops.Centroid(input[i], out item.X, out item.Y, out item.Z);
                item.Index = new PrimitiveId(type, i).Value;
            }
        }

        private readonly ReadOnlySpan<int> SlotsOf(PrimitiveType type) => InputToSlot.Slice(Counts.Offset(type), Counts[type]);

        /// <summary>Replaces every primitive by that of <paramref name="input"/>, which has the same counts.</summary>
        public void Store(in MixedInput input)
        {
            Store(input.Spheres, Spheres, SlotsOf(PrimitiveType.Sphere));
            Store(input.Boxes, Boxes, SlotsOf(PrimitiveType.Aabb));
            Store(input.Capsules, Capsules, SlotsOf(PrimitiveType.Capsule));
            Store(input.Triangles, Triangles, SlotsOf(PrimitiveType.Triangle));
            Store(input.Obbs, Obbs, SlotsOf(PrimitiveType.Obb));
        }

        private static void Store<T>(ReadOnlySpan<T> input, Span<T> prims, ReadOnlySpan<int> slots)
        {
            for (int i = 0; i < input.Length; i++) prims[slots[i]] = input[i];
        }

        /// <summary>Copies the primitives of one type to <paramref name="input"/>, in input order.</summary>
        public void Load<T>(ReadOnlySpan<T> prims, PrimitiveType type, Span<T> input)
        {
            ReadOnlySpan<int> slots = SlotsOf(type);
            for (int i = 0; i < slots.Length; i++) input[i] = prims[slots[i]];
        }

        /// <summary>
        /// Recomputes every box. Goes through the primitives type by type instead of leaf by leaf, so the type is never
        /// looked up; that takes about 0.6 to 0.9 times as long as <see cref="FlatBvh{T, TOps}.Refit"/> over the references.
        /// </summary>
        public void Refit()
        {
            for (int i = 0; i < Nodes.Length; i++)
                if (Nodes[i].Count > 0) Nodes[i].Box = Box3.Empty;
            GrowLeaves<Sphere4, SphereOps>(Spheres, PrimitiveType.Sphere);
            GrowLeaves<Aabb, AabbOps>(Boxes, PrimitiveType.Aabb);
            GrowLeaves<Capsule, CapsuleOps>(Capsules, PrimitiveType.Capsule);
            GrowLeaves<Triangle, TriangleOps>(Triangles, PrimitiveType.Triangle);
            GrowLeaves<Obb, ObbOps>(Obbs, PrimitiveType.Obb);
            for (int i = Nodes.Length - 1; i >= 0; i--)
            {
                ref var n = ref Nodes[i];
                if (n.Count == 0) n.Box = Box3.Union(Nodes[i + 1].Box, Nodes[n.Start].Box);
            }
        }

        private void GrowLeaves<T, TOps>(ReadOnlySpan<T> prims, PrimitiveType type) where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            var ops = new TOps();
            ReadOnlySpan<int> nodes = SlotToNode.Slice(Counts.Offset(type), Counts[type]);
            for (int i = 0; i < nodes.Length; i++) ops.Grow(prims[i], ref Nodes[nodes[i]].Box);
        }
    }
}
