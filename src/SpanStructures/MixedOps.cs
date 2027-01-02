using System.Runtime.CompilerServices;

namespace SpanStructures
{
    /// <summary>The primitives of a mixed tree, one packed array per type.</summary>
    internal interface IMixedStore
    {
        ref readonly Sphere4 Sphere(int index);
        ref readonly Aabb Aabb(int index);
        ref readonly Capsule Capsule(int index);
        ref readonly Triangle Triangle(int index);
        ref readonly Obb Obb(int index);
    }

    /// <summary><see cref="IMixedStore"/> over arrays.</summary>
    internal struct ArrayMixedStore : IMixedStore
    {
        public Sphere4[] Spheres;
        public Aabb[] Boxes;
        public Capsule[] Capsules;
        public Triangle[] Triangles;
        public Obb[] Obbs;

        [MethodImpl(MethodImplOptions.AggressiveInlining)] public ref readonly Sphere4 Sphere(int index) => ref Spheres[index];
        [MethodImpl(MethodImplOptions.AggressiveInlining)] public ref readonly Aabb Aabb(int index) => ref Boxes[index];
        [MethodImpl(MethodImplOptions.AggressiveInlining)] public ref readonly Capsule Capsule(int index) => ref Capsules[index];
        [MethodImpl(MethodImplOptions.AggressiveInlining)] public ref readonly Triangle Triangle(int index) => ref Triangles[index];
        [MethodImpl(MethodImplOptions.AggressiveInlining)] public ref readonly Obb Obb(int index) => ref Obbs[index];
    }

    /// <summary>
    /// Lets the trees hold references (type and position in <typeparamref name="TStore"/>) where they otherwise hold
    /// primitives. Every method calls the ops of the primitive behind the reference.
    /// </summary>
    internal struct MixedOps<TStore> : IPrimitiveOps<PrimitiveId> where TStore : struct, IMixedStore
    {
        public TStore Store;

        public void Grow(in PrimitiveId p, ref Box3 box)
        {
            int i = p.Index;
            switch (p.Type)
            {
                case PrimitiveType.Sphere: new SphereOps().Grow(Store.Sphere(i), ref box); break;
                case PrimitiveType.Aabb: new AabbOps().Grow(Store.Aabb(i), ref box); break;
                case PrimitiveType.Capsule: new CapsuleOps().Grow(Store.Capsule(i), ref box); break;
                case PrimitiveType.Triangle: new TriangleOps().Grow(Store.Triangle(i), ref box); break;
                default: new ObbOps().Grow(Store.Obb(i), ref box); break;
            }
        }

        public Box3 Bounds(in PrimitiveId p)
        {
            int i = p.Index;
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().Bounds(Store.Sphere(i));
                case PrimitiveType.Aabb: return new AabbOps().Bounds(Store.Aabb(i));
                case PrimitiveType.Capsule: return new CapsuleOps().Bounds(Store.Capsule(i));
                case PrimitiveType.Triangle: return new TriangleOps().Bounds(Store.Triangle(i));
                default: return new ObbOps().Bounds(Store.Obb(i));
            }
        }

        public void Centroid(in PrimitiveId p, out double x, out double y, out double z)
        {
            int i = p.Index;
            switch (p.Type)
            {
                case PrimitiveType.Sphere: new SphereOps().Centroid(Store.Sphere(i), out x, out y, out z); break;
                case PrimitiveType.Aabb: new AabbOps().Centroid(Store.Aabb(i), out x, out y, out z); break;
                case PrimitiveType.Capsule: new CapsuleOps().Centroid(Store.Capsule(i), out x, out y, out z); break;
                case PrimitiveType.Triangle: new TriangleOps().Centroid(Store.Triangle(i), out x, out y, out z); break;
                default: new ObbOps().Centroid(Store.Obb(i), out x, out y, out z); break;
            }
        }

        public Box3 FatBounds(in PrimitiveId p, double marginAbsolute, double marginRelative)
        {
            int i = p.Index;
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().FatBounds(Store.Sphere(i), marginAbsolute, marginRelative);
                case PrimitiveType.Aabb: return new AabbOps().FatBounds(Store.Aabb(i), marginAbsolute, marginRelative);
                case PrimitiveType.Capsule: return new CapsuleOps().FatBounds(Store.Capsule(i), marginAbsolute, marginRelative);
                case PrimitiveType.Triangle: return new TriangleOps().FatBounds(Store.Triangle(i), marginAbsolute, marginRelative);
                default: return new ObbOps().FatBounds(Store.Obb(i), marginAbsolute, marginRelative);
            }
        }

        public bool OverlapsSphere(in PrimitiveId p, double x, double y, double z, double r)
        {
            int i = p.Index;
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().OverlapsSphere(Store.Sphere(i), x, y, z, r);
                case PrimitiveType.Aabb: return new AabbOps().OverlapsSphere(Store.Aabb(i), x, y, z, r);
                case PrimitiveType.Capsule: return new CapsuleOps().OverlapsSphere(Store.Capsule(i), x, y, z, r);
                case PrimitiveType.Triangle: return new TriangleOps().OverlapsSphere(Store.Triangle(i), x, y, z, r);
                default: return new ObbOps().OverlapsSphere(Store.Obb(i), x, y, z, r);
            }
        }

        public bool ContainsPoint(in PrimitiveId p, double x, double y, double z)
        {
            int i = p.Index;
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().ContainsPoint(Store.Sphere(i), x, y, z);
                case PrimitiveType.Aabb: return new AabbOps().ContainsPoint(Store.Aabb(i), x, y, z);
                case PrimitiveType.Capsule: return new CapsuleOps().ContainsPoint(Store.Capsule(i), x, y, z);
                case PrimitiveType.Triangle: return new TriangleOps().ContainsPoint(Store.Triangle(i), x, y, z);
                default: return new ObbOps().ContainsPoint(Store.Obb(i), x, y, z);
            }
        }

        public double Ray(in PrimitiveId p, in RayQuery ray)
        {
            int i = p.Index;
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().Ray(Store.Sphere(i), ray);
                case PrimitiveType.Aabb: return new AabbOps().Ray(Store.Aabb(i), ray);
                case PrimitiveType.Capsule: return new CapsuleOps().Ray(Store.Capsule(i), ray);
                case PrimitiveType.Triangle: return new TriangleOps().Ray(Store.Triangle(i), ray);
                default: return new ObbOps().Ray(Store.Obb(i), ray);
            }
        }

        public double Distance(in PrimitiveId p, double x, double y, double z)
        {
            int i = p.Index;
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().Distance(Store.Sphere(i), x, y, z);
                case PrimitiveType.Aabb: return new AabbOps().Distance(Store.Aabb(i), x, y, z);
                case PrimitiveType.Capsule: return new CapsuleOps().Distance(Store.Capsule(i), x, y, z);
                case PrimitiveType.Triangle: return new TriangleOps().Distance(Store.Triangle(i), x, y, z);
                default: return new ObbOps().Distance(Store.Obb(i), x, y, z);
            }
        }

        public bool MayOverlap(in PrimitiveId p, in Box3 box)
        {
            int i = p.Index;
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new MixedPairs().MayOverlap(Store.Sphere(i), box);
                case PrimitiveType.Aabb: return new MixedPairs().MayOverlap(Store.Aabb(i), box);
                case PrimitiveType.Capsule: return new MixedPairs().MayOverlap(Store.Capsule(i), box);
                case PrimitiveType.Triangle: return new MixedPairs().MayOverlap(Store.Triangle(i), box);
                default: return new MixedPairs().MayOverlap(Store.Obb(i), box);
            }
        }

        public bool Overlaps(in PrimitiveId a, in PrimitiveId b)
        {
            int i = a.Index;
            switch (a.Type)
            {
                case PrimitiveType.Sphere: return Overlaps<Sphere4, MixedPairs>(Store.Sphere(i), b);
                case PrimitiveType.Aabb: return Overlaps<Aabb, MixedPairs>(Store.Aabb(i), b);
                case PrimitiveType.Capsule: return Overlaps<Capsule, MixedPairs>(Store.Capsule(i), b);
                case PrimitiveType.Triangle: return Overlaps<Triangle, MixedPairs>(Store.Triangle(i), b);
                default: return Overlaps<Obb, MixedPairs>(Store.Obb(i), b);
            }
        }

        /// <summary>The pair test of a primitive and the one behind a reference.</summary>
        public bool Overlaps<T, TPairs>(in T a, in PrimitiveId b) where TPairs : struct, IPairTests<T>
        {
            int i = b.Index;
            switch (b.Type)
            {
                case PrimitiveType.Sphere: return new TPairs().Overlaps(a, Store.Sphere(i));
                case PrimitiveType.Aabb: return new TPairs().Overlaps(a, Store.Aabb(i));
                case PrimitiveType.Capsule: return new TPairs().Overlaps(a, Store.Capsule(i));
                case PrimitiveType.Triangle: return new TPairs().Overlaps(a, Store.Triangle(i));
                default: return new TPairs().Overlaps(a, Store.Obb(i));
            }
        }
    }

    /// <summary>The tests of a <typeparamref name="T"/> against every primitive type.</summary>
    internal interface IPairTests<T>
    {
        /// <summary>Node test. Covers every type in the node: each test below is false unless the bounds of the two meet.</summary>
        bool MayOverlap(in T a, in Box3 box);
        bool Overlaps(in T a, in Sphere4 b);
        bool Overlaps(in T a, in Aabb b);
        bool Overlaps(in T a, in Capsule b);
        bool Overlaps(in T a, in Triangle b);
        bool Overlaps(in T a, in Obb b);
    }

    /// <summary>
    /// The pair tests of a mixed tree, the same in either order. Two primitives of one type use that type's ops. A sphere
    /// with a capsule, triangle or <see cref="Obb"/> also needs both node tests against the other's bounds: the exact test
    /// alone can pass by rounding where a node test fails, and the pair would then depend on the tree.
    /// </summary>
    internal struct MixedPairs : IPairTests<Sphere4>, IPairTests<Aabb>, IPairTests<Capsule>, IPairTests<Triangle>, IPairTests<Obb>
    {
        public bool MayOverlap(in Sphere4 a, in Box3 box) => new SphereOps().MayOverlap(a, box);
        public bool MayOverlap(in Aabb a, in Box3 box) => new AabbOps().MayOverlap(a, box);
        public bool MayOverlap(in Capsule a, in Box3 box) => new CapsuleOps().MayOverlap(a, box);
        /// <summary>The triangle's bounds against the node, where <see cref="TriangleOps"/> skips every node.</summary>
        public bool MayOverlap(in Triangle a, in Box3 box) => a.BoundsMeet(box);
        public bool MayOverlap(in Obb a, in Box3 box) => new ObbOps().MayOverlap(a, box);

        public bool Overlaps(in Sphere4 a, in Sphere4 b) => new SphereOps().Overlaps(a, b);
        public bool Overlaps(in Sphere4 a, in Aabb b) => b.OverlapsSphere(a.X, a.Y, a.Z, a.R);
        public bool Overlaps(in Sphere4 a, in Capsule b) =>
            b.OverlapsSphere(a.X, a.Y, a.Z, a.R) &&
            new SphereOps().MayOverlap(a, new CapsuleOps().Bounds(b)) && new CapsuleOps().MayOverlap(b, new SphereOps().Bounds(a));
        public bool Overlaps(in Sphere4 a, in Triangle b) =>
            b.OverlapsSphere(a.X, a.Y, a.Z, a.R) &&
            new SphereOps().MayOverlap(a, new TriangleOps().Bounds(b)) && b.BoundsMeet(new SphereOps().Bounds(a));
        public bool Overlaps(in Sphere4 a, in Obb b) =>
            b.BoundsMeet(new SphereOps().Bounds(a)) && b.OverlapsSphere(a.X, a.Y, a.Z, a.R) &&
            new SphereOps().MayOverlap(a, new ObbOps().Bounds(b));

        public bool Overlaps(in Aabb a, in Sphere4 b) => Overlaps(b, a);
        public bool Overlaps(in Aabb a, in Aabb b) => new AabbOps().Overlaps(a, b);
        public bool Overlaps(in Aabb a, in Capsule b) => b.Overlaps(a);
        public bool Overlaps(in Aabb a, in Triangle b) => b.Overlaps(a);
        public bool Overlaps(in Aabb a, in Obb b) => b.Overlaps(a);

        public bool Overlaps(in Capsule a, in Sphere4 b) => Overlaps(b, a);
        public bool Overlaps(in Capsule a, in Aabb b) => a.Overlaps(b);
        public bool Overlaps(in Capsule a, in Capsule b) => new CapsuleOps().Overlaps(a, b);
        public bool Overlaps(in Capsule a, in Triangle b) => b.Overlaps(a);
        public bool Overlaps(in Capsule a, in Obb b) => b.Overlaps(a);

        public bool Overlaps(in Triangle a, in Sphere4 b) => Overlaps(b, a);
        public bool Overlaps(in Triangle a, in Aabb b) => a.Overlaps(b);
        public bool Overlaps(in Triangle a, in Capsule b) => a.Overlaps(b);
        /// <summary>Two triangles never overlap, as in <see cref="TriangleOps"/>.</summary>
        public bool Overlaps(in Triangle a, in Triangle b) => false;
        public bool Overlaps(in Triangle a, in Obb b) => b.Overlaps(a);

        public bool Overlaps(in Obb a, in Sphere4 b) => Overlaps(b, a);
        public bool Overlaps(in Obb a, in Aabb b) => a.Overlaps(b);
        public bool Overlaps(in Obb a, in Capsule b) => a.Overlaps(b);
        public bool Overlaps(in Obb a, in Triangle b) => a.Overlaps(b);
        public bool Overlaps(in Obb a, in Obb b) => new ObbOps().Overlaps(a, b);
    }

    /// <summary>A caller's volume, as a volume over references.</summary>
    internal struct MixedVolume<TQ, TStore> : IVolumeQuery<PrimitiveId> where TQ : struct, IMixedVolumeQuery where TStore : struct, IMixedStore
    {
        public TQ Volume;
        public TStore Store;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool MayOverlap(in Box3 nodeBox) => NodeTest<TQ, Sphere4>(ref Volume, nodeBox);

        /// <summary>Picks one of the node tests that <typeparamref name="TV"/> inherits, which are all the same method.</summary>
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static bool NodeTest<TV, T>(ref TV volume, in Box3 nodeBox) where T : unmanaged where TV : struct, IVolumeQuery<T> =>
            volume.MayOverlap(nodeBox);

        public bool Overlaps(in PrimitiveId item)
        {
            int i = item.Index;
            switch (item.Type)
            {
                case PrimitiveType.Sphere: return Volume.Overlaps(Store.Sphere(i));
                case PrimitiveType.Aabb: return Volume.Overlaps(Store.Aabb(i));
                case PrimitiveType.Capsule: return Volume.Overlaps(Store.Capsule(i));
                case PrimitiveType.Triangle: return Volume.Overlaps(Store.Triangle(i));
                default: return Volume.Overlaps(Store.Obb(i));
            }
        }
    }

    /// <summary>A primitive, as a volume over references: visits what forms a pair with it.</summary>
    internal struct MixedPrimitiveVolume<T, TPairs, TStore> : IVolumeQuery<PrimitiveId> where TPairs : struct, IPairTests<T> where TStore : struct, IMixedStore
    {
        public T Primitive;
        public MixedOps<TStore> Ops;

        public bool MayOverlap(in Box3 nodeBox) => new TPairs().MayOverlap(Primitive, nodeBox);
        public bool Overlaps(in PrimitiveId item) => Ops.Overlaps<T, TPairs>(Primitive, item);
    }
}
