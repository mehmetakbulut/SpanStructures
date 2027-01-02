using System;
using System.Collections.Generic;
using BenchmarkDotNet.Attributes;
using BenchmarkDotNet.Configs;

namespace SpanStructures.Benchmarks
{
    /// <summary>The types of a mixed scene. The type of each primitive is random.</summary>
    public enum MixedSceneTypes
    {
        SphereBox,
        SphereBoxCapsuleTriangle,
        /// <summary>Spheres, boxes and capsules, and one oriented box in fifty.</summary>
        SphereBoxCapsuleFewObbs,
    }

    /// <summary>
    /// A scene of N primitives of several types, held as one mixed tree and as one tree per type. Each benchmark of the
    /// per-type trees does what gives the same answer: it queries all the trees, and finds the pairs of different types
    /// by querying one tree with the primitives of another. <see cref="Setup"/> checks that both agree on every result.
    /// </summary>
    [MemoryDiagnoser]
    [GroupBenchmarksBy(BenchmarkLogicalGroupRule.ByCategory)]
    [CategoriesColumn]
    public class MixedSceneBenchmarks
    {
        public const int Queries = 2000;
        private const double Cell = 100_000;

        [ParamsAllValues]
        public MixedSceneTypes Scene;

        [Params(1_000, 10_000, 100_000)]
        public int N;

        private sealed class Typed<T, TOps> where T : unmanaged where TOps : struct, IPrimitiveOps<T>
        {
            public T[] A = null!, B = null!;
            public readonly FlatPrimitiveBvh<T, TOps> Built = new(), Refitted = new();
            public DynamicPrimitiveTree<T, TOps> Dynamic = null!;
            public int[] Proxies = null!;

            public void Setup(List<T> a, List<T> b)
            {
                A = a.ToArray();
                B = b.ToArray();
                Built.Build(A);
                Refitted.Build(A);
                Dynamic = new DynamicPrimitiveTree<T, TOps>(2 * A.Length + 2, marginAbsolute: 2_000);
                Proxies = new int[A.Length];
                for (int i = 0; i < A.Length; i++) Proxies[i] = Dynamic.CreateProxy(A[i], i);
            }

            public void Build() => Built.Build(A);

            public void SetRefit(bool flip)
            {
                var src = flip ? B : A;
                for (int i = 0; i < src.Length; i++) Refitted.Set(i, src[i]);
                Refitted.Refit();
            }

            public void Move(bool flip)
            {
                var src = flip ? B : A;
                for (int i = 0; i < src.Length; i++) Dynamic.MoveProxy(Proxies[i], src[i]);
            }
        }

        /// <summary>Counts the boxes a capsule overlaps among those its bounding sphere reaches.</summary>
        private struct CapsuleBoxVisitor : IHitVisitor
        {
            public Aabb[] Boxes;
            public Capsule Capsule;
            public int Count;
            public bool Hit(int index) { if (Capsule.Overlaps(Boxes[index])) Count++; return true; }
        }

        /// <summary>Counts the triangles a capsule overlaps among those its bounding sphere reaches.</summary>
        private struct CapsuleTriangleVisitor : IHitVisitor
        {
            public Triangle[] Triangles;
            public Capsule Capsule;
            public int Count;
            public bool Hit(int index) { if (Triangles[index].Overlaps(Capsule)) Count++; return true; }
        }

        /// <summary>Counts the triangles a box overlaps among those its bounding sphere reaches.</summary>
        private struct BoxTriangleVisitor : IHitVisitor
        {
            public Triangle[] Triangles;
            public Aabb Box;
            public int Count;
            public bool Hit(int index) { if (Triangles[index].Overlaps(Box)) Count++; return true; }
        }

        /// <summary>Counts the boxes an oriented box overlaps among those its bounding sphere reaches.</summary>
        private struct ObbBoxVisitor : IHitVisitor
        {
            public Aabb[] Boxes;
            public Obb Obb;
            public int Count;
            public bool Hit(int index) { if (Obb.Overlaps(Boxes[index])) Count++; return true; }
        }

        /// <summary>Counts the capsules an oriented box overlaps among those its bounding sphere reaches.</summary>
        private struct ObbCapsuleVisitor : IHitVisitor
        {
            public Capsule[] Capsules;
            public Obb Obb;
            public int Count;
            public bool Hit(int index) { if (Obb.Overlaps(Capsules[index])) Count++; return true; }
        }

        private bool HasCapsules => Scene != MixedSceneTypes.SphereBox;
        private bool HasTriangles => Scene == MixedSceneTypes.SphereBoxCapsuleTriangle;
        private bool HasObbs => Scene == MixedSceneTypes.SphereBoxCapsuleFewObbs;

        private readonly Typed<Sphere4, SphereOps> _spheres = new();
        private readonly Typed<Aabb, AabbOps> _boxes = new();
        private readonly Typed<Capsule, CapsuleOps> _capsules = new();
        private readonly Typed<Triangle, TriangleOps> _triangles = new();
        private readonly Typed<Obb, ObbOps> _obbs = new();
        private readonly FlatMixedBvh _built = new(), _refitted = new();
        private DynamicMixedTree _dynamic = null!;
        private int[] _sphereIds = null!, _boxIds = null!, _capsuleIds = null!, _triangleIds = null!, _obbIds = null!;
        private Sphere4[] _queries = null!;
        private double[] _points = null!, _rays = null!;
        private bool _flip;

        private PrimitiveType RandomType(Random rng)
        {
            if (Scene == MixedSceneTypes.SphereBox) return (PrimitiveType)rng.Next(2);
            if (Scene == MixedSceneTypes.SphereBoxCapsuleTriangle) return (PrimitiveType)rng.Next(4);
            return rng.Next(50) == 0 ? PrimitiveType.Obb : (PrimitiveType)rng.Next(3);
        }

        private static void Add<T, TGenerator>(Random rng, List<T> a, List<T> b, double x, double y, double z, double size, double dx, double dy)
            where T : unmanaged where TGenerator : struct, IPrimitiveGenerator<T>
        {
            T p = new TGenerator().Make(rng, x, y, z, size);
            a.Add(p);
            b.Add(new TGenerator().Shift(p, dx, dy));
        }

        [GlobalSetup]
        public void Setup()
        {
            var rng = new Random(1);
            double side = Cell * Math.Pow(N, 1.0 / 3);
            var spheresA = new List<Sphere4>(); var spheresB = new List<Sphere4>();
            var boxesA = new List<Aabb>(); var boxesB = new List<Aabb>();
            var capsulesA = new List<Capsule>(); var capsulesB = new List<Capsule>();
            var trianglesA = new List<Triangle>(); var trianglesB = new List<Triangle>();
            var obbsA = new List<Obb>(); var obbsB = new List<Obb>();
            var centers = new (double X, double Y, double Z)[N];
            _dynamic = new DynamicMixedTree(2 * N + 2, marginAbsolute: 2_000);
            var ids = new List<int>[5];
            for (int i = 0; i < ids.Length; i++) ids[i] = new List<int>();
            for (int i = 0; i < N; i++)
            {
                double x = (rng.NextDouble() - 0.5) * side, y = (rng.NextDouble() - 0.5) * side, z = (rng.NextDouble() - 0.5) * side, size = 100 + rng.NextDouble() * 9_900;
                double dx = (rng.NextDouble() - 0.5) * 2_000, dy = (rng.NextDouble() - 0.5) * 2_000;
                centers[i] = (x, y, z);
                PrimitiveType type = RandomType(rng);
                int id;
                switch (type)
                {
                    case PrimitiveType.Sphere:
                        Add<Sphere4, SphereGenerator>(rng, spheresA, spheresB, x, y, z, size, dx, dy);
                        id = _dynamic.CreateProxy(spheresA[^1], i);
                        break;
                    case PrimitiveType.Aabb:
                        Add<Aabb, AabbGenerator>(rng, boxesA, boxesB, x, y, z, size, dx, dy);
                        id = _dynamic.CreateProxy(boxesA[^1], i);
                        break;
                    case PrimitiveType.Capsule:
                        Add<Capsule, CapsuleGenerator>(rng, capsulesA, capsulesB, x, y, z, size, dx, dy);
                        id = _dynamic.CreateProxy(capsulesA[^1], i);
                        break;
                    case PrimitiveType.Triangle:
                        Add<Triangle, TriangleGenerator>(rng, trianglesA, trianglesB, x, y, z, size, dx, dy);
                        id = _dynamic.CreateProxy(trianglesA[^1], i);
                        break;
                    default:
                        Add<Obb, ObbGenerator>(rng, obbsA, obbsB, x, y, z, size, dx, dy);
                        id = _dynamic.CreateProxy(obbsA[^1], i);
                        break;
                }
                ids[(int)type].Add(id);
            }
            (_sphereIds, _boxIds, _capsuleIds, _triangleIds, _obbIds) = (ids[0].ToArray(), ids[1].ToArray(), ids[2].ToArray(), ids[3].ToArray(), ids[4].ToArray());
            _spheres.Setup(spheresA, spheresB);
            _boxes.Setup(boxesA, boxesB);
            _capsules.Setup(capsulesA, capsulesB);
            _triangles.Setup(trianglesA, trianglesB);
            _obbs.Setup(obbsA, obbsB);
            FlatBuild_MixedTree();
            _refitted.Build(_spheres.A, _boxes.A, _capsules.A, _triangles.A, _obbs.A);

            // Sphere queries (radius 0.5 to 2 cells) and point queries are centred on primitives, so they have hits.
            // Rays and nearest queries start anywhere in the scene: a ray from inside a primitive would stop at t = 0.
            _queries = new Sphere4[Queries];
            _points = new double[Queries * 3];
            _rays = new double[Queries * 6];
            for (int i = 0; i < Queries; i++)
            {
                var c = centers[rng.Next(N)];
                _queries[i] = new Sphere4(c.X, c.Y, c.Z, Cell * (0.5 + rng.NextDouble() * 1.5));
                _points[i * 3] = (rng.NextDouble() - 0.5) * side; _points[i * 3 + 1] = (rng.NextDouble() - 0.5) * side; _points[i * 3 + 2] = (rng.NextDouble() - 0.5) * side;
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5, l = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                _rays[i * 6] = _points[i * 3]; _rays[i * 6 + 1] = _points[i * 3 + 1]; _rays[i * 6 + 2] = _points[i * 3 + 2];
                _rays[i * 6 + 3] = dx / l; _rays[i * 6 + 4] = dy / l; _rays[i * 6 + 5] = dz / l;
            }

            Check("sphere query hits", QuerySphere_MixedTree(), QuerySphere_TreePerType());
            Check("point query hits", QueryPoint_MixedTree(), QueryPoint_TreePerType());
            Check("sum of ray distances", RayCastClosest_MixedTree(), RayCastClosest_TreePerType());
            Check("sum of nearest distances", Nearest_MixedTree(), Nearest_TreePerType());
            Check("overlapping pairs", OverlappingPairs_MixedTree(), OverlappingPairs_TreePerType());
        }

        private static void Check<TValue>(string what, TValue mixed, TValue perType) where TValue : IEquatable<TValue>
        {
            if (!mixed.Equals(perType)) throw new InvalidOperationException($"{what}: {mixed} from the mixed tree, {perType} from the trees per type");
        }

        [Benchmark, BenchmarkCategory("FlatBuild")]
        public void FlatBuild_MixedTree() => _built.Build(_spheres.A, _boxes.A, _capsules.A, _triangles.A, _obbs.A);

        [Benchmark(Baseline = true), BenchmarkCategory("FlatBuild")]
        public void FlatBuild_TreePerType()
        {
            _spheres.Build(); _boxes.Build();
            if (HasCapsules) _capsules.Build();
            if (HasTriangles) _triangles.Build();
            if (HasObbs) _obbs.Build();
        }

        /// <summary>Sets every primitive, alternating between the two positions, then refits.</summary>
        [Benchmark, BenchmarkCategory("FlatSetRefit")]
        public void FlatSetRefit_MixedTree()
        {
            _flip = !_flip;
            Set(_refitted, _flip ? _spheres.B : _spheres.A, _flip ? _boxes.B : _boxes.A, _flip ? _capsules.B : _capsules.A,
                _flip ? _triangles.B : _triangles.A, _flip ? _obbs.B : _obbs.A);
            _refitted.Refit();
        }

        private static void Set(FlatMixedBvh bvh, Sphere4[] spheres, Aabb[] boxes, Capsule[] capsules, Triangle[] triangles, Obb[] obbs)
        {
            for (int i = 0; i < spheres.Length; i++) bvh.Set(i, spheres[i]);
            for (int i = 0; i < boxes.Length; i++) bvh.Set(i, boxes[i]);
            for (int i = 0; i < capsules.Length; i++) bvh.Set(i, capsules[i]);
            for (int i = 0; i < triangles.Length; i++) bvh.Set(i, triangles[i]);
            for (int i = 0; i < obbs.Length; i++) bvh.Set(i, obbs[i]);
        }

        [Benchmark(Baseline = true), BenchmarkCategory("FlatSetRefit")]
        public void FlatSetRefit_TreePerType()
        {
            _flip = !_flip;
            _spheres.SetRefit(_flip); _boxes.SetRefit(_flip);
            if (HasCapsules) _capsules.SetRefit(_flip);
            if (HasTriangles) _triangles.SetRefit(_flip);
            if (HasObbs) _obbs.SetRefit(_flip);
        }

        /// <summary>Moves every proxy by up to 1 km, alternating between the two positions.</summary>
        [Benchmark, BenchmarkCategory("DynamicMove")]
        public void DynamicMove_MixedTree()
        {
            _flip = !_flip;
            var spheres = _flip ? _spheres.B : _spheres.A;
            var boxes = _flip ? _boxes.B : _boxes.A;
            var capsules = _flip ? _capsules.B : _capsules.A;
            var triangles = _flip ? _triangles.B : _triangles.A;
            var obbs = _flip ? _obbs.B : _obbs.A;
            for (int i = 0; i < spheres.Length; i++) _dynamic.MoveProxy(_sphereIds[i], spheres[i]);
            for (int i = 0; i < boxes.Length; i++) _dynamic.MoveProxy(_boxIds[i], boxes[i]);
            for (int i = 0; i < capsules.Length; i++) _dynamic.MoveProxy(_capsuleIds[i], capsules[i]);
            for (int i = 0; i < triangles.Length; i++) _dynamic.MoveProxy(_triangleIds[i], triangles[i]);
            for (int i = 0; i < obbs.Length; i++) _dynamic.MoveProxy(_obbIds[i], obbs[i]);
        }

        [Benchmark(Baseline = true), BenchmarkCategory("DynamicMove")]
        public void DynamicMove_TreePerType()
        {
            _flip = !_flip;
            _spheres.Move(_flip); _boxes.Move(_flip);
            if (HasCapsules) _capsules.Move(_flip);
            if (HasTriangles) _triangles.Move(_flip);
            if (HasObbs) _obbs.Move(_flip);
        }

        [Benchmark(OperationsPerInvoke = Queries), BenchmarkCategory("QuerySphere")]
        public long QuerySphere_MixedTree()
        {
            var v = new CountVisitor();
            for (int i = 0; i < Queries; i++) _built.QuerySphere(_queries[i].X, _queries[i].Y, _queries[i].Z, _queries[i].R, ref v);
            return v.Count;
        }

        [Benchmark(Baseline = true, OperationsPerInvoke = Queries), BenchmarkCategory("QuerySphere")]
        public long QuerySphere_TreePerType()
        {
            var v = new CountVisitor();
            for (int i = 0; i < Queries; i++)
            {
                double x = _queries[i].X, y = _queries[i].Y, z = _queries[i].Z, r = _queries[i].R;
                _spheres.Built.QuerySphere(x, y, z, r, ref v);
                _boxes.Built.QuerySphere(x, y, z, r, ref v);
                if (HasCapsules) _capsules.Built.QuerySphere(x, y, z, r, ref v);
                if (HasTriangles) _triangles.Built.QuerySphere(x, y, z, r, ref v);
                if (HasObbs) _obbs.Built.QuerySphere(x, y, z, r, ref v);
            }
            return v.Count;
        }

        [Benchmark(OperationsPerInvoke = Queries), BenchmarkCategory("QueryPoint")]
        public long QueryPoint_MixedTree()
        {
            var v = new CountVisitor();
            for (int i = 0; i < Queries; i++) _built.QueryPoint(_queries[i].X, _queries[i].Y, _queries[i].Z, ref v);
            return v.Count;
        }

        [Benchmark(Baseline = true, OperationsPerInvoke = Queries), BenchmarkCategory("QueryPoint")]
        public long QueryPoint_TreePerType()
        {
            var v = new CountVisitor();
            for (int i = 0; i < Queries; i++)
            {
                double x = _queries[i].X, y = _queries[i].Y, z = _queries[i].Z;
                _spheres.Built.QueryPoint(x, y, z, ref v);
                _boxes.Built.QueryPoint(x, y, z, ref v);
                if (HasCapsules) _capsules.Built.QueryPoint(x, y, z, ref v);
                if (HasTriangles) _triangles.Built.QueryPoint(x, y, z, ref v);
                if (HasObbs) _obbs.Built.QueryPoint(x, y, z, ref v);
            }
            return v.Count;
        }

        [Benchmark(OperationsPerInvoke = Queries), BenchmarkCategory("RayCastClosest")]
        public double RayCastClosest_MixedTree()
        {
            double sum = 0;
            for (int i = 0; i < _rays.Length; i += 6)
                if (_built.RayCastClosest(_rays[i], _rays[i + 1], _rays[i + 2], _rays[i + 3], _rays[i + 4], _rays[i + 5], double.PositiveInfinity, out double t) >= 0)
                    sum += t;
            return sum;
        }

        /// <summary>Each tree is cast into only as far as the closest hit so far.</summary>
        [Benchmark(Baseline = true, OperationsPerInvoke = Queries), BenchmarkCategory("RayCastClosest")]
        public double RayCastClosest_TreePerType()
        {
            double sum = 0;
            for (int i = 0; i < Queries; i++)
            {
                double ox = _rays[i * 6], oy = _rays[i * 6 + 1], oz = _rays[i * 6 + 2], dx = _rays[i * 6 + 3], dy = _rays[i * 6 + 4], dz = _rays[i * 6 + 5];
                double best = double.PositiveInfinity;
                if (_spheres.Built.RayCastClosest(ox, oy, oz, dx, dy, dz, best, out double t) >= 0) best = t;
                if (_boxes.Built.RayCastClosest(ox, oy, oz, dx, dy, dz, best, out t) >= 0) best = t;
                if (HasCapsules && _capsules.Built.RayCastClosest(ox, oy, oz, dx, dy, dz, best, out t) >= 0) best = t;
                if (HasTriangles && _triangles.Built.RayCastClosest(ox, oy, oz, dx, dy, dz, best, out t) >= 0) best = t;
                if (HasObbs && _obbs.Built.RayCastClosest(ox, oy, oz, dx, dy, dz, best, out t) >= 0) best = t;
                if (best < double.PositiveInfinity) sum += best;
            }
            return sum;
        }

        [Benchmark(OperationsPerInvoke = Queries), BenchmarkCategory("Nearest")]
        public double Nearest_MixedTree()
        {
            double sum = 0;
            for (int i = 0; i < _points.Length; i += 3)
                if (_built.Nearest(_points[i], _points[i + 1], _points[i + 2], out double d) >= 0)
                    sum += d;
            return sum;
        }

        /// <summary>Each tree is searched only as far as the nearest primitive so far.</summary>
        [Benchmark(Baseline = true, OperationsPerInvoke = Queries), BenchmarkCategory("Nearest")]
        public double Nearest_TreePerType()
        {
            double sum = 0;
            for (int i = 0; i < Queries; i++)
            {
                double x = _points[i * 3], y = _points[i * 3 + 1], z = _points[i * 3 + 2];
                double best = double.PositiveInfinity;
                if (_spheres.Built.Nearest(x, y, z, best, out double d) >= 0) best = d;
                if (_boxes.Built.Nearest(x, y, z, best, out d) >= 0) best = d;
                if (HasCapsules && _capsules.Built.Nearest(x, y, z, best, out d) >= 0) best = d;
                if (HasTriangles && _triangles.Built.Nearest(x, y, z, best, out d) >= 0) best = d;
                if (HasObbs && _obbs.Built.Nearest(x, y, z, best, out d) >= 0) best = d;
                if (best < double.PositiveInfinity) sum += best;
            }
            return sum;
        }

        [Benchmark, BenchmarkCategory("OverlappingPairs")]
        public long OverlappingPairs_MixedTree()
        {
            var v = new CountVisitor();
            _built.ForEachOverlappingPair(ref v);
            return v.Count;
        }

        /// <summary>
        /// Pairs of one type come from that type's tree. Pairs of two types need a query per primitive: each sphere
        /// queries the other trees. With its bounding sphere, each capsule queries the box and triangle trees, each box
        /// the triangle tree, and each oriented box the box and capsule trees, and tests what it finds. Two triangles
        /// are never a pair.
        /// </summary>
        [Benchmark(Baseline = true), BenchmarkCategory("OverlappingPairs")]
        public long OverlappingPairs_TreePerType()
        {
            var v = new CountVisitor();
            _spheres.Built.ForEachOverlappingPair(ref v);
            _boxes.Built.ForEachOverlappingPair(ref v);
            if (HasCapsules) _capsules.Built.ForEachOverlappingPair(ref v);
            if (HasObbs) _obbs.Built.ForEachOverlappingPair(ref v);
            var spheres = _spheres.A;
            for (int i = 0; i < spheres.Length; i++)
            {
                _boxes.Built.QuerySphere(spheres[i].X, spheres[i].Y, spheres[i].Z, spheres[i].R, ref v);
                if (HasCapsules) _capsules.Built.QuerySphere(spheres[i].X, spheres[i].Y, spheres[i].Z, spheres[i].R, ref v);
                if (HasTriangles) _triangles.Built.QuerySphere(spheres[i].X, spheres[i].Y, spheres[i].Z, spheres[i].R, ref v);
                if (HasObbs) _obbs.Built.QuerySphere(spheres[i].X, spheres[i].Y, spheres[i].Z, spheres[i].R, ref v);
            }
            var capsules = _capsules.A;
            var cv = new CapsuleBoxVisitor { Boxes = _boxes.A };
            var ct = new CapsuleTriangleVisitor { Triangles = _triangles.A };
            for (int i = 0; i < capsules.Length; i++)
            {
                ref readonly var c = ref capsules[i];
                double hx = 0.5 * (c.BX - c.AX), hy = 0.5 * (c.BY - c.AY), hz = 0.5 * (c.BZ - c.AZ), r = Math.Sqrt(hx * hx + hy * hy + hz * hz) + c.R;
                cv.Capsule = c;
                ct.Capsule = c;
                _boxes.Built.QuerySphere(c.AX + hx, c.AY + hy, c.AZ + hz, r, ref cv);
                if (HasTriangles) _triangles.Built.QuerySphere(c.AX + hx, c.AY + hy, c.AZ + hz, r, ref ct);
            }
            var boxes = _boxes.A;
            var bt = new BoxTriangleVisitor { Triangles = _triangles.A };
            for (int i = 0; HasTriangles && i < boxes.Length; i++)
            {
                ref readonly var b = ref boxes[i];
                double hx = 0.5 * (b.MaxX - b.MinX), hy = 0.5 * (b.MaxY - b.MinY), hz = 0.5 * (b.MaxZ - b.MinZ);
                bt.Box = b;
                _triangles.Built.QuerySphere(b.MinX + hx, b.MinY + hy, b.MinZ + hz, Math.Sqrt(hx * hx + hy * hy + hz * hz), ref bt);
            }
            var obbs = _obbs.A;
            var ob = new ObbBoxVisitor { Boxes = _boxes.A };
            var oc = new ObbCapsuleVisitor { Capsules = _capsules.A };
            for (int i = 0; i < obbs.Length; i++)
            {
                ref readonly var o = ref obbs[i];
                double r = Math.Sqrt(o.HU * o.HU + o.HV * o.HV + o.HW * o.HW);
                ob.Obb = o;
                oc.Obb = o;
                _boxes.Built.QuerySphere(o.X, o.Y, o.Z, r, ref ob);
                _capsules.Built.QuerySphere(o.X, o.Y, o.Z, r, ref oc);
            }
            return v.Count + cv.Count + ct.Count + bt.Count + ob.Count + oc.Count;
        }
    }
}
