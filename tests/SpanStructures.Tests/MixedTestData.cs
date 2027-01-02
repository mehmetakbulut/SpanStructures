using System;
using System.Collections.Generic;
using System.Linq;
using SpanStructures;

namespace SpanStructures.Tests
{
    /// <summary>A primitive of any type, for scenes and oracles. The library has no such type: its mixed trees take one input per type.</summary>
    internal struct AnyPrimitive
    {
        public PrimitiveType Type;
        public Sphere4 Sphere;
        public Aabb Aabb;
        public Capsule Capsule;
        public Triangle Triangle;
        public Obb Obb;

        public static implicit operator AnyPrimitive(Sphere4 p) => new AnyPrimitive { Type = PrimitiveType.Sphere, Sphere = p };
        public static implicit operator AnyPrimitive(Aabb p) => new AnyPrimitive { Type = PrimitiveType.Aabb, Aabb = p };
        public static implicit operator AnyPrimitive(Capsule p) => new AnyPrimitive { Type = PrimitiveType.Capsule, Capsule = p };
        public static implicit operator AnyPrimitive(Triangle p) => new AnyPrimitive { Type = PrimitiveType.Triangle, Triangle = p };
        public static implicit operator AnyPrimitive(Obb p) => new AnyPrimitive { Type = PrimitiveType.Obb, Obb = p };
    }

    /// <summary>The oracle of the mixed trees: the ops of the primitive, and for two of different types the pair tests of the mixed trees.</summary>
    internal struct AnyOps : IPrimitiveOps<AnyPrimitive>
    {
        public void Grow(in AnyPrimitive p, ref Box3 box)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: new SphereOps().Grow(p.Sphere, ref box); break;
                case PrimitiveType.Aabb: new AabbOps().Grow(p.Aabb, ref box); break;
                case PrimitiveType.Capsule: new CapsuleOps().Grow(p.Capsule, ref box); break;
                case PrimitiveType.Triangle: new TriangleOps().Grow(p.Triangle, ref box); break;
                default: new ObbOps().Grow(p.Obb, ref box); break;
            }
        }

        public Box3 Bounds(in AnyPrimitive p)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().Bounds(p.Sphere);
                case PrimitiveType.Aabb: return new AabbOps().Bounds(p.Aabb);
                case PrimitiveType.Capsule: return new CapsuleOps().Bounds(p.Capsule);
                case PrimitiveType.Triangle: return new TriangleOps().Bounds(p.Triangle);
                default: return new ObbOps().Bounds(p.Obb);
            }
        }

        public void Centroid(in AnyPrimitive p, out double x, out double y, out double z)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: new SphereOps().Centroid(p.Sphere, out x, out y, out z); break;
                case PrimitiveType.Aabb: new AabbOps().Centroid(p.Aabb, out x, out y, out z); break;
                case PrimitiveType.Capsule: new CapsuleOps().Centroid(p.Capsule, out x, out y, out z); break;
                case PrimitiveType.Triangle: new TriangleOps().Centroid(p.Triangle, out x, out y, out z); break;
                default: new ObbOps().Centroid(p.Obb, out x, out y, out z); break;
            }
        }

        public Box3 FatBounds(in AnyPrimitive p, double marginAbsolute, double marginRelative)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().FatBounds(p.Sphere, marginAbsolute, marginRelative);
                case PrimitiveType.Aabb: return new AabbOps().FatBounds(p.Aabb, marginAbsolute, marginRelative);
                case PrimitiveType.Capsule: return new CapsuleOps().FatBounds(p.Capsule, marginAbsolute, marginRelative);
                case PrimitiveType.Triangle: return new TriangleOps().FatBounds(p.Triangle, marginAbsolute, marginRelative);
                default: return new ObbOps().FatBounds(p.Obb, marginAbsolute, marginRelative);
            }
        }

        public bool OverlapsSphere(in AnyPrimitive p, double x, double y, double z, double r)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().OverlapsSphere(p.Sphere, x, y, z, r);
                case PrimitiveType.Aabb: return new AabbOps().OverlapsSphere(p.Aabb, x, y, z, r);
                case PrimitiveType.Capsule: return new CapsuleOps().OverlapsSphere(p.Capsule, x, y, z, r);
                case PrimitiveType.Triangle: return new TriangleOps().OverlapsSphere(p.Triangle, x, y, z, r);
                default: return new ObbOps().OverlapsSphere(p.Obb, x, y, z, r);
            }
        }

        public bool ContainsPoint(in AnyPrimitive p, double x, double y, double z)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().ContainsPoint(p.Sphere, x, y, z);
                case PrimitiveType.Aabb: return new AabbOps().ContainsPoint(p.Aabb, x, y, z);
                case PrimitiveType.Capsule: return new CapsuleOps().ContainsPoint(p.Capsule, x, y, z);
                case PrimitiveType.Triangle: return new TriangleOps().ContainsPoint(p.Triangle, x, y, z);
                default: return new ObbOps().ContainsPoint(p.Obb, x, y, z);
            }
        }

        public double Ray(in AnyPrimitive p, in RayQuery ray)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().Ray(p.Sphere, ray);
                case PrimitiveType.Aabb: return new AabbOps().Ray(p.Aabb, ray);
                case PrimitiveType.Capsule: return new CapsuleOps().Ray(p.Capsule, ray);
                case PrimitiveType.Triangle: return new TriangleOps().Ray(p.Triangle, ray);
                default: return new ObbOps().Ray(p.Obb, ray);
            }
        }

        public double Distance(in AnyPrimitive p, double x, double y, double z)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new SphereOps().Distance(p.Sphere, x, y, z);
                case PrimitiveType.Aabb: return new AabbOps().Distance(p.Aabb, x, y, z);
                case PrimitiveType.Capsule: return new CapsuleOps().Distance(p.Capsule, x, y, z);
                case PrimitiveType.Triangle: return new TriangleOps().Distance(p.Triangle, x, y, z);
                default: return new ObbOps().Distance(p.Obb, x, y, z);
            }
        }

        public bool MayOverlap(in AnyPrimitive p, in Box3 box)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return new MixedPairs().MayOverlap(p.Sphere, box);
                case PrimitiveType.Aabb: return new MixedPairs().MayOverlap(p.Aabb, box);
                case PrimitiveType.Capsule: return new MixedPairs().MayOverlap(p.Capsule, box);
                case PrimitiveType.Triangle: return new MixedPairs().MayOverlap(p.Triangle, box);
                default: return new MixedPairs().MayOverlap(p.Obb, box);
            }
        }

        public bool Overlaps(in AnyPrimitive a, in AnyPrimitive b)
        {
            switch (a.Type)
            {
                case PrimitiveType.Sphere: return With<Sphere4, MixedPairs>(a.Sphere, b);
                case PrimitiveType.Aabb: return With<Aabb, MixedPairs>(a.Aabb, b);
                case PrimitiveType.Capsule: return With<Capsule, MixedPairs>(a.Capsule, b);
                case PrimitiveType.Triangle: return With<Triangle, MixedPairs>(a.Triangle, b);
                default: return With<Obb, MixedPairs>(a.Obb, b);
            }
        }

        private static bool With<T, TPairs>(in T a, in AnyPrimitive b) where TPairs : struct, IPairTests<T>
        {
            switch (b.Type)
            {
                case PrimitiveType.Sphere: return new TPairs().Overlaps(a, b.Sphere);
                case PrimitiveType.Aabb: return new TPairs().Overlaps(a, b.Aabb);
                case PrimitiveType.Capsule: return new TPairs().Overlaps(a, b.Capsule);
                case PrimitiveType.Triangle: return new TPairs().Overlaps(a, b.Triangle);
                default: return new TPairs().Overlaps(a, b.Obb);
            }
        }
    }

    /// <summary>A volume of the mixed trees as a volume over <see cref="AnyPrimitive"/>.</summary>
    internal struct AnyVolume<TQ> : IVolumeQuery<AnyPrimitive> where TQ : struct, IMixedVolumeQuery
    {
        public TQ Volume;

        public AnyVolume(TQ volume) { Volume = volume; }

        public bool MayOverlap(in Box3 nodeBox)
        {
            bool sphere = NodeTest<TQ, Sphere4>(Volume, nodeBox);
            if (NodeTest<TQ, Aabb>(Volume, nodeBox) != sphere || NodeTest<TQ, Capsule>(Volume, nodeBox) != sphere ||
                NodeTest<TQ, Triangle>(Volume, nodeBox) != sphere || NodeTest<TQ, Obb>(Volume, nodeBox) != sphere)
                throw new InvalidOperationException("The node test depends on the type");
            return sphere;
        }

        private static bool NodeTest<TV, T>(TV volume, in Box3 box) where T : unmanaged where TV : struct, IVolumeQuery<T> => volume.MayOverlap(box);

        public bool Overlaps(in AnyPrimitive item)
        {
            switch (item.Type)
            {
                case PrimitiveType.Sphere: return Volume.Overlaps(item.Sphere);
                case PrimitiveType.Aabb: return Volume.Overlaps(item.Aabb);
                case PrimitiveType.Capsule: return Volume.Overlaps(item.Capsule);
                case PrimitiveType.Triangle: return Volume.Overlaps(item.Triangle);
                default: return Volume.Overlaps(item.Obb);
            }
        }
    }

    /// <summary>A scene split into the inputs of a mixed tree, with the id of each primitive.</summary>
    internal sealed class MixedScene
    {
        public readonly Sphere4[] Spheres;
        public readonly Aabb[] Boxes;
        public readonly Capsule[] Capsules;
        public readonly Triangle[] Triangles;
        public readonly Obb[] Obbs;
        /// <summary><see cref="PrimitiveId.Value"/> of each element of the scene.</summary>
        public readonly int[] Ids;

        public MixedScene(AnyPrimitive[] scene)
        {
            Spheres = scene.Where(p => p.Type == PrimitiveType.Sphere).Select(p => p.Sphere).ToArray();
            Boxes = scene.Where(p => p.Type == PrimitiveType.Aabb).Select(p => p.Aabb).ToArray();
            Capsules = scene.Where(p => p.Type == PrimitiveType.Capsule).Select(p => p.Capsule).ToArray();
            Triangles = scene.Where(p => p.Type == PrimitiveType.Triangle).Select(p => p.Triangle).ToArray();
            Obbs = scene.Where(p => p.Type == PrimitiveType.Obb).Select(p => p.Obb).ToArray();
            var next = new int[5];
            Ids = scene.Select(p => new PrimitiveId(p.Type, next[(int)p.Type]++).Value).ToArray();
        }

        public void Build(FlatMixedBvh bvh) => bvh.Build(Spheres, Boxes, Capsules, Triangles, Obbs);

        public bool Update(FlatMixedBvh bvh, double threshold) => bvh.Update(Spheres, Boxes, Capsules, Triangles, Obbs, threshold);

        public FlatMixedBvh Flat(int leafSize = FlatBvh.DefaultLeafSize)
        {
            var bvh = new FlatMixedBvh { LeafSize = leafSize };
            Build(bvh);
            return bvh;
        }
    }

    /// <summary>Mixed scenes, and the queries of the mixed trees in the form <see cref="PrimitiveHarness{T, TOps}"/> gives the oracle's.</summary>
    internal static class MixedTestData
    {
        /// <summary>Scenes this dense have overlapping pairs of every type combination; at <see cref="BvhTestData.Side"/> they have none.</summary>
        internal const double DenseSide = 2.5e5;

        private struct Collect : IHitVisitor, IPairVisitor
        {
            public List<int> Hits;
            public List<(int, int)> Pairs;
            public bool Hit(int index) { Hits.Add(index); return true; }
            public void Pair(int a, int b) => Pairs.Add(a < b ? (a, b) : (b, a));
        }

        public static QueryResults Run(FlatMixedBvh tree, TestQuery[] queries)
        {
            var r = new QueryResults();
            foreach (var q in queries)
            {
                var v = new Collect { Hits = new List<int>() };
                tree.QuerySphere(q.X, q.Y, q.Z, q.R, ref v);
                r.SphereHits.Add(BvhTestData.Sorted(v.Hits));
                v = new Collect { Hits = new List<int>() };
                tree.QueryPoint(q.PX, q.PY, q.PZ, ref v);
                r.PointHits.Add(BvhTestData.Sorted(v.Hits));
                r.ClosestRay.Add(tree.RayCastClosest(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ, double.PositiveInfinity, out double t));
                r.ClosestRayT.Add(t);
                r.Nearest.Add(tree.Nearest(q.X, q.Y, q.Z, out _));
            }
            var pairs = new Collect { Pairs = new List<(int, int)>() };
            tree.ForEachOverlappingPair(ref pairs);
            r.Pairs = pairs.Pairs.OrderBy(p => p).ToArray();
            return r;
        }

        public static (int, double)[] NearestK(FlatMixedBvh tree, double x, double y, double z, int k, double maxDistance)
        {
            var hits = new BvhHit[k];
            int count = tree.NearestK(x, y, z, hits, maxDistance);
            return hits.Take(count).Select(h => (h.Index, h.Distance)).ToArray();
        }

        public static int[] Query<TQ>(FlatMixedBvh tree, TQ volume) where TQ : struct, IMixedVolumeQuery
        {
            var v = new Collect { Hits = new List<int>() };
            tree.Query(ref volume, ref v);
            return BvhTestData.Sorted(v.Hits);
        }

        public static int[] QueryOverlaps(FlatMixedBvh tree, AnyPrimitive p)
        {
            var v = new Collect { Hits = new List<int>() };
            switch (p.Type)
            {
                case PrimitiveType.Sphere: tree.QueryOverlaps(p.Sphere, ref v); break;
                case PrimitiveType.Aabb: tree.QueryOverlaps(p.Aabb, ref v); break;
                case PrimitiveType.Capsule: tree.QueryOverlaps(p.Capsule, ref v); break;
                case PrimitiveType.Triangle: tree.QueryOverlaps(p.Triangle, ref v); break;
                default: tree.QueryOverlaps(p.Obb, ref v); break;
            }
            return BvhTestData.Sorted(v.Hits);
        }

        public static QueryResults Run(DynamicMixedTree tree, TestQuery[] queries)
        {
            var r = new QueryResults();
            foreach (var q in queries)
            {
                var v = new Collect { Hits = new List<int>() };
                tree.QuerySphere(q.X, q.Y, q.Z, q.R, ref v);
                r.SphereHits.Add(BvhTestData.Sorted(v.Hits));
                v = new Collect { Hits = new List<int>() };
                tree.QueryPoint(q.PX, q.PY, q.PZ, ref v);
                r.PointHits.Add(BvhTestData.Sorted(v.Hits));
                r.ClosestRay.Add(tree.RayCastClosest(q.X, q.Y, q.Z, q.DX, q.DY, q.DZ, double.PositiveInfinity, out double t));
                r.ClosestRayT.Add(t);
                r.Nearest.Add(tree.Nearest(q.X, q.Y, q.Z, out _));
            }
            var pairs = new Collect { Pairs = new List<(int, int)>() };
            tree.ForEachOverlappingPair(ref pairs);
            r.Pairs = pairs.Pairs.OrderBy(p => p).ToArray();
            return r;
        }

        public static (int, double)[] NearestK(DynamicMixedTree tree, double x, double y, double z, int k, double maxDistance)
        {
            var hits = new BvhHit[k];
            int count = tree.NearestK(x, y, z, hits, maxDistance);
            return hits.Take(count).Select(h => (h.Index, h.Distance)).ToArray();
        }

        public static int[] Query<TQ>(DynamicMixedTree tree, TQ volume) where TQ : struct, IMixedVolumeQuery
        {
            var v = new Collect { Hits = new List<int>() };
            tree.Query(ref volume, ref v);
            return BvhTestData.Sorted(v.Hits);
        }

        public static int[] QueryOverlaps(DynamicMixedTree tree, AnyPrimitive p)
        {
            var v = new Collect { Hits = new List<int>() };
            switch (p.Type)
            {
                case PrimitiveType.Sphere: tree.QueryOverlaps(p.Sphere, ref v); break;
                case PrimitiveType.Aabb: tree.QueryOverlaps(p.Aabb, ref v); break;
                case PrimitiveType.Capsule: tree.QueryOverlaps(p.Capsule, ref v); break;
                case PrimitiveType.Triangle: tree.QueryOverlaps(p.Triangle, ref v); break;
                default: tree.QueryOverlaps(p.Obb, ref v); break;
            }
            return BvhTestData.Sorted(v.Hits);
        }

        public static int Create(DynamicMixedTree tree, AnyPrimitive p, int userData)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return tree.CreateProxy(p.Sphere, userData);
                case PrimitiveType.Aabb: return tree.CreateProxy(p.Aabb, userData);
                case PrimitiveType.Capsule: return tree.CreateProxy(p.Capsule, userData);
                case PrimitiveType.Triangle: return tree.CreateProxy(p.Triangle, userData);
                default: return tree.CreateProxy(p.Obb, userData);
            }
        }

        public static bool Move(DynamicMixedTree tree, int id, AnyPrimitive p)
        {
            switch (p.Type)
            {
                case PrimitiveType.Sphere: return tree.MoveProxy(id, p.Sphere);
                case PrimitiveType.Aabb: return tree.MoveProxy(id, p.Aabb);
                case PrimitiveType.Capsule: return tree.MoveProxy(id, p.Capsule);
                case PrimitiveType.Triangle: return tree.MoveProxy(id, p.Triangle);
                default: return tree.MoveProxy(id, p.Obb);
            }
        }

        public static AnyPrimitive Get(DynamicMixedTree tree, int id)
        {
            switch (tree.TypeOf(id))
            {
                case PrimitiveType.Sphere: return tree.GetSphere(id);
                case PrimitiveType.Aabb: return tree.GetAabb(id);
                case PrimitiveType.Capsule: return tree.GetCapsule(id);
                case PrimitiveType.Triangle: return tree.GetTriangle(id);
                default: return tree.GetObb(id);
            }
        }

        public static void Set(FlatMixedBvh bvh, PrimitiveId id, AnyPrimitive p)
        {
            switch (id.Type)
            {
                case PrimitiveType.Sphere: bvh.Set(id.Index, p.Sphere); break;
                case PrimitiveType.Aabb: bvh.Set(id.Index, p.Aabb); break;
                case PrimitiveType.Capsule: bvh.Set(id.Index, p.Capsule); break;
                case PrimitiveType.Triangle: bvh.Set(id.Index, p.Triangle); break;
                default: bvh.Set(id.Index, p.Obb); break;
            }
        }

        public static AnyPrimitive Get(FlatMixedBvh bvh, PrimitiveId id)
        {
            switch (id.Type)
            {
                case PrimitiveType.Sphere: return bvh.GetSphere(id.Index);
                case PrimitiveType.Aabb: return bvh.GetAabb(id.Index);
                case PrimitiveType.Capsule: return bvh.GetCapsule(id.Index);
                case PrimitiveType.Triangle: return bvh.GetTriangle(id.Index);
                default: return bvh.GetObb(id.Index);
            }
        }

        /// <summary>Primitives that match nothing: a NaN or invalid one of each type.</summary>
        internal static AnyPrimitive[] Unmatchable() => new AnyPrimitive[]
        {
            new Sphere4(double.NaN, 0, 0, 1e9), new Sphere4(0, 0, 0, double.NaN),
            new Aabb(1, 0, 0, -1, 1e9, 1e9), new Aabb(double.NaN, -1e9, -1e9, 1e9, 1e9, 1e9),
            new Capsule(0, double.NaN, 0, 1, 1, 1, 1e9), new Capsule(0, 0, 0, 1, 1, 1, double.NaN),
            new Triangle(0, 0, 0, 1, 1, 1, 2, 2, 2), new Triangle(0, 0, 0, 1e9, 0, double.NaN, 0, 1e9, 0),
            new Obb(0, 0, 0, 1, 0, 0, 0, 1, 0, 1e9, -1, 1e9), new Obb(0, double.NaN, 0, 1, 0, 0, 0, 1, 0, 1e9, 1e9, 1e9),
            Obb.FromRotation(0, 0, 0, 0, 0, 0, 0, 1e9, 1e9, 1e9),
        };

        internal static Sphere4 MakeSphere(Random rng, int i, double side)
        {
            double r = 100 + rng.NextDouble() * 20_000;
            return new Sphere4(U(rng, side), U(rng, side), U(rng, side), i % 11 == 7 ? -r : i % 13 == 6 ? 0 : r);
        }

        /// <summary>Every 7th box is flat.</summary>
        internal static Aabb MakeBox(Random rng, int i, double side)
        {
            double x = U(rng, side), y = U(rng, side), z = U(rng, side);
            double hx = 100 + rng.NextDouble() * 20_000, hy = 100 + rng.NextDouble() * 20_000, hz = 100 + rng.NextDouble() * 20_000;
            if (i % 7 == 3) hy = 0;
            return new Aabb(x - hx, y - hy, z - hz, x + hx, y + hy, z + hz);
        }

        /// <summary>Every 9th capsule is degenerate (A == B), every 5th axis-aligned, every 11th has a negative and every 13th a zero radius.</summary>
        internal static Capsule MakeCapsule(Random rng, int i, double side)
        {
            double x = U(rng, side), y = U(rng, side), z = U(rng, side);
            double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5;
            if (i % 5 == 1) { dx = 1; dy = 0; dz = 0; }
            double l = Math.Sqrt(dx * dx + dy * dy + dz * dz), h = i % 9 == 4 ? 0 : rng.NextDouble() * 20_000 / l;
            double r = 100 + rng.NextDouble() * 20_000;
            if (i % 11 == 7) r = -r;
            if (i % 13 == 6) r = 0;
            return new Capsule(x - dx * h, y - dy * h, z - dz * h, x + dx * h, y + dy * h, z + dz * h, r);
        }

        internal static Triangle MakeTriangle(Random rng, int i, double side)
        {
            double x = U(rng, side), y = U(rng, side), z = U(rng, side);
            double R() => (rng.NextDouble() - 0.5) * 40_000;
            var t = new Triangle(x + R(), y + R(), z + R(), x + R(), y + R(), z + R(), x + R(), y + R(), z + R());
            if (i % 6 == 2) t.AZ = t.BZ = t.CZ = z;
            return t;
        }

        /// <summary>Random orientation, and the axes of the world for every 5th box. Every 7th box is flat.</summary>
        internal static Obb MakeObb(Random rng, int i, double side)
        {
            double R() => rng.NextDouble() - 0.5;
            var b = Obb.FromRotation(U(rng, side), U(rng, side), U(rng, side), R(), R(), R(), R(),
                100 + rng.NextDouble() * 20_000, i % 7 == 3 ? 0 : 100 + rng.NextDouble() * 20_000, 100 + rng.NextDouble() * 20_000);
            if (i % 5 == 1) b.SetRotation(0, 0, 0, 1);
            return b;
        }

        internal static double U(Random rng, double side) => (rng.NextDouble() - 0.5) * side;

        /// <summary>Primitives of the five types in random order, with the special cases of the Make methods.</summary>
        internal static AnyPrimitive[] RandomPrimitives(int n, int seed, double side = DenseSide)
        {
            var rng = new Random(seed);
            var s = new AnyPrimitive[n];
            for (int i = 0; i < n; i++)
                switch (rng.Next(5))
                {
                    case 0: s[i] = MakeSphere(rng, i, side); break;
                    case 4: s[i] = MakeObb(rng, i, side); break;
                    case 1: s[i] = MakeBox(rng, i, side); break;
                    case 2: s[i] = MakeCapsule(rng, i, side); break;
                    default: s[i] = MakeTriangle(rng, i, side); break;
                }
            return s;
        }

        internal static AnyPrimitive Scale(AnyPrimitive s, double k)
        {
            switch (s.Type)
            {
                case PrimitiveType.Sphere: return new Sphere4(s.Sphere.X * k, s.Sphere.Y * k, s.Sphere.Z * k, s.Sphere.R * k);
                case PrimitiveType.Aabb: return new Aabb(s.Aabb.MinX * k, s.Aabb.MinY * k, s.Aabb.MinZ * k, s.Aabb.MaxX * k, s.Aabb.MaxY * k, s.Aabb.MaxZ * k);
                case PrimitiveType.Capsule:
                    var c = s.Capsule;
                    return new Capsule(c.AX * k, c.AY * k, c.AZ * k, c.BX * k, c.BY * k, c.BZ * k, c.R * k);
                case PrimitiveType.Triangle:
                    var t = s.Triangle;
                    return new Triangle(t.AX * k, t.AY * k, t.AZ * k, t.BX * k, t.BY * k, t.BZ * k, t.CX * k, t.CY * k, t.CZ * k);
                default:
                    var b = s.Obb;
                    b.X *= k; b.Y *= k; b.Z *= k; b.HU *= k; b.HV *= k; b.HW *= k;
                    return b;
            }
        }

        /// <summary>Spheres and capsules with R &lt; 0 keep the sphere tree's fat box, which can be smaller than the bounds.</summary>
        internal static bool FatExempt(AnyPrimitive s) =>
            (s.Type == PrimitiveType.Sphere && s.Sphere.R < 0) || (s.Type == PrimitiveType.Capsule && s.Capsule.R < 0);

        /// <summary>A sphere inside the shape, so that point queries land inside spheres, boxes and capsules.</summary>
        internal static Sphere4 StandIn(AnyPrimitive s)
        {
            switch (s.Type)
            {
                case PrimitiveType.Sphere: return s.Sphere;
                case PrimitiveType.Aabb:
                    var b = s.Aabb;
                    double hx = 0.5 * (b.MaxX - b.MinX), hy = 0.5 * (b.MaxY - b.MinY), hz = 0.5 * (b.MaxZ - b.MinZ);
                    return new Sphere4(0.5 * b.MinX + 0.5 * b.MaxX, 0.5 * b.MinY + 0.5 * b.MaxY, 0.5 * b.MinZ + 0.5 * b.MaxZ, Math.Min(hx, Math.Min(hy, hz)));
                case PrimitiveType.Capsule: return new Sphere4(s.Capsule.AX, s.Capsule.AY, s.Capsule.AZ, s.Capsule.R);
                case PrimitiveType.Triangle: return new Sphere4(s.Triangle.AX, s.Triangle.AY, s.Triangle.AZ, 1000);
                default: return new Sphere4(s.Obb.X, s.Obb.Y, s.Obb.Z, Math.Min(s.Obb.HU, Math.Min(s.Obb.HV, s.Obb.HW)));
            }
        }

        internal static TestQuery[] Queries(AnyPrimitive[] shapes, int count, int seed, double minR = 0, double maxR = 1e5) =>
            BvhTestData.RandomQueries(shapes.Select(StandIn).ToArray(), count, seed, minR, maxR);

        internal static AnyPrimitive Shift(AnyPrimitive s, double dx)
        {
            switch (s.Type)
            {
                case PrimitiveType.Sphere: s.Sphere.X += dx; break;
                case PrimitiveType.Aabb: s.Aabb.MinX += dx; s.Aabb.MaxX += dx; break;
                case PrimitiveType.Capsule: s.Capsule.AX += dx; s.Capsule.BX += dx; break;
                case PrimitiveType.Triangle: s.Triangle.AX += dx; s.Triangle.BX += dx; s.Triangle.CX += dx; break;
                case PrimitiveType.Obb: s.Obb.X += dx; break;
            }
            return s;
        }
    }
}
