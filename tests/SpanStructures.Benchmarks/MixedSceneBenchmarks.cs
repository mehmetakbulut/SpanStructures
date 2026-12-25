using System;
using System.Collections.Generic;
using BenchmarkDotNet.Attributes;
using BenchmarkDotNet.Configs;

namespace SpanStructures.Benchmarks
{
    /// <summary>
    /// A scene of N primitives, each a sphere, box, capsule or triangle at random, held two ways: as one tree of
    /// <see cref="Shape"/>, and as one tree per type holding the same primitives. Each benchmark of the per-type trees
    /// does what gives the same answer: it queries all four trees, and finds the pairs of different types by querying
    /// one tree with the primitives of another. <see cref="Setup"/> checks that both sides agree on every result.
    /// </summary>
    [MemoryDiagnoser]
    [GroupBenchmarksBy(BenchmarkLogicalGroupRule.ByCategory)]
    [CategoriesColumn]
    public class MixedSceneBenchmarks
    {
        public const int Queries = 2000;
        private const double Cell = 100_000;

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

        private readonly Typed<Shape, ShapeOps> _shapes = new();
        private readonly Typed<Sphere4, SphereOps> _spheres = new();
        private readonly Typed<Aabb, AabbOps> _boxes = new();
        private readonly Typed<Capsule, CapsuleOps> _capsules = new();
        private readonly Typed<Triangle, TriangleOps> _triangles = new();
        private Sphere4[] _queries = null!;
        private double[] _points = null!, _rays = null!;
        private bool _flip;

        [GlobalSetup]
        public void Setup()
        {
            var rng = new Random(1);
            double side = Cell * Math.Pow(N, 1.0 / 3);
            var shapesA = new List<Shape>();
            var shapesB = new List<Shape>();
            var spheresA = new List<Sphere4>(); var spheresB = new List<Sphere4>();
            var boxesA = new List<Aabb>(); var boxesB = new List<Aabb>();
            var capsulesA = new List<Capsule>(); var capsulesB = new List<Capsule>();
            var trianglesA = new List<Triangle>(); var trianglesB = new List<Triangle>();
            for (int i = 0; i < N; i++)
            {
                double x = (rng.NextDouble() - 0.5) * side, y = (rng.NextDouble() - 0.5) * side, z = (rng.NextDouble() - 0.5) * side, size = 100 + rng.NextDouble() * 9_900;
                double dx = (rng.NextDouble() - 0.5) * 2_000, dy = (rng.NextDouble() - 0.5) * 2_000;
                // the type is random per primitive: the types are mixed through the tree, not stored in runs
                switch (rng.Next(4))
                {
                    case 0:
                        var s = new SphereGenerator().Make(rng, x, y, z, size);
                        var s2 = new SphereGenerator().Shift(s, dx, dy);
                        spheresA.Add(s); spheresB.Add(s2); shapesA.Add(s); shapesB.Add(s2);
                        break;
                    case 1:
                        var b = new AabbGenerator().Make(rng, x, y, z, size);
                        var b2 = new AabbGenerator().Shift(b, dx, dy);
                        boxesA.Add(b); boxesB.Add(b2); shapesA.Add(b); shapesB.Add(b2);
                        break;
                    case 2:
                        var c = new CapsuleGenerator().Make(rng, x, y, z, size);
                        var c2 = new CapsuleGenerator().Shift(c, dx, dy);
                        capsulesA.Add(c); capsulesB.Add(c2); shapesA.Add(c); shapesB.Add(c2);
                        break;
                    default:
                        var t = new TriangleGenerator().Make(rng, x, y, z, size);
                        var t2 = new TriangleGenerator().Shift(t, dx, dy);
                        trianglesA.Add(t); trianglesB.Add(t2); shapesA.Add(t); shapesB.Add(t2);
                        break;
                }
            }
            _shapes.Setup(shapesA, shapesB);
            _spheres.Setup(spheresA, spheresB);
            _boxes.Setup(boxesA, boxesB);
            _capsules.Setup(capsulesA, capsulesB);
            _triangles.Setup(trianglesA, trianglesB);

            // Sphere queries (radius 0.5 to 2 cells) and point queries are centred on primitives, so they have hits.
            // Rays and nearest queries start anywhere in the scene: a ray from inside a primitive would stop at t = 0.
            var ops = new ShapeOps();
            _queries = new Sphere4[Queries];
            _points = new double[Queries * 3];
            _rays = new double[Queries * 6];
            for (int i = 0; i < Queries; i++)
            {
                ops.Centroid(_shapes.A[rng.Next(N)], out double cx, out double cy, out double cz);
                _queries[i] = new Sphere4(cx, cy, cz, Cell * (0.5 + rng.NextDouble() * 1.5));
                _points[i * 3] = (rng.NextDouble() - 0.5) * side; _points[i * 3 + 1] = (rng.NextDouble() - 0.5) * side; _points[i * 3 + 2] = (rng.NextDouble() - 0.5) * side;
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5, l = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                _rays[i * 6] = _points[i * 3]; _rays[i * 6 + 1] = _points[i * 3 + 1]; _rays[i * 6 + 2] = _points[i * 3 + 2];
                _rays[i * 6 + 3] = dx / l; _rays[i * 6 + 4] = dy / l; _rays[i * 6 + 5] = dz / l;
            }

            Check("sphere query hits", QuerySphere_OneShapeTree(), QuerySphere_TreePerType());
            Check("point query hits", QueryPoint_OneShapeTree(), QueryPoint_TreePerType());
            Check("sum of ray distances", RayCastClosest_OneShapeTree(), RayCastClosest_TreePerType());
            Check("sum of nearest distances", Nearest_OneShapeTree(), Nearest_TreePerType());
            Check("overlapping pairs", OverlappingPairs_OneShapeTree(), OverlappingPairs_TreePerType());
        }

        private static void Check<TValue>(string what, TValue oneTree, TValue perType) where TValue : IEquatable<TValue>
        {
            if (!oneTree.Equals(perType)) throw new InvalidOperationException($"{what}: {oneTree} from the tree of shapes, {perType} from the trees per type");
        }

        [Benchmark, BenchmarkCategory("FlatBuild")]
        public void FlatBuild_OneShapeTree() => _shapes.Build();

        [Benchmark(Baseline = true), BenchmarkCategory("FlatBuild")]
        public void FlatBuild_TreePerType()
        {
            _spheres.Build(); _boxes.Build(); _capsules.Build(); _triangles.Build();
        }

        /// <summary>Sets every primitive, alternating between the two positions, then refits.</summary>
        [Benchmark, BenchmarkCategory("FlatSetRefit")]
        public void FlatSetRefit_OneShapeTree() => _shapes.SetRefit(_flip = !_flip);

        [Benchmark(Baseline = true), BenchmarkCategory("FlatSetRefit")]
        public void FlatSetRefit_TreePerType()
        {
            _flip = !_flip;
            _spheres.SetRefit(_flip); _boxes.SetRefit(_flip); _capsules.SetRefit(_flip); _triangles.SetRefit(_flip);
        }

        /// <summary>Moves every proxy by up to 1 km, alternating between the two positions.</summary>
        [Benchmark, BenchmarkCategory("DynamicMove")]
        public void DynamicMove_OneShapeTree() => _shapes.Move(_flip = !_flip);

        [Benchmark(Baseline = true), BenchmarkCategory("DynamicMove")]
        public void DynamicMove_TreePerType()
        {
            _flip = !_flip;
            _spheres.Move(_flip); _boxes.Move(_flip); _capsules.Move(_flip); _triangles.Move(_flip);
        }

        [Benchmark(OperationsPerInvoke = Queries), BenchmarkCategory("QuerySphere")]
        public long QuerySphere_OneShapeTree()
        {
            var v = new CountVisitor();
            for (int i = 0; i < Queries; i++) _shapes.Built.QuerySphere(_queries[i].X, _queries[i].Y, _queries[i].Z, _queries[i].R, ref v);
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
                _capsules.Built.QuerySphere(x, y, z, r, ref v);
                _triangles.Built.QuerySphere(x, y, z, r, ref v);
            }
            return v.Count;
        }

        [Benchmark(OperationsPerInvoke = Queries), BenchmarkCategory("QueryPoint")]
        public long QueryPoint_OneShapeTree()
        {
            var v = new CountVisitor();
            for (int i = 0; i < Queries; i++) _shapes.Built.QueryPoint(_queries[i].X, _queries[i].Y, _queries[i].Z, ref v);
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
                _capsules.Built.QueryPoint(x, y, z, ref v);
                _triangles.Built.QueryPoint(x, y, z, ref v);
            }
            return v.Count;
        }

        [Benchmark(OperationsPerInvoke = Queries), BenchmarkCategory("RayCastClosest")]
        public double RayCastClosest_OneShapeTree()
        {
            double sum = 0;
            for (int i = 0; i < Queries; i++)
                if (_shapes.Built.RayCastClosest(_rays[i * 6], _rays[i * 6 + 1], _rays[i * 6 + 2], _rays[i * 6 + 3], _rays[i * 6 + 4], _rays[i * 6 + 5], double.PositiveInfinity, out double t) >= 0)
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
                if (_capsules.Built.RayCastClosest(ox, oy, oz, dx, dy, dz, best, out t) >= 0) best = t;
                if (_triangles.Built.RayCastClosest(ox, oy, oz, dx, dy, dz, best, out t) >= 0) best = t;
                if (best < double.PositiveInfinity) sum += best;
            }
            return sum;
        }

        [Benchmark(OperationsPerInvoke = Queries), BenchmarkCategory("Nearest")]
        public double Nearest_OneShapeTree()
        {
            double sum = 0;
            for (int i = 0; i < Queries; i++)
                if (_shapes.Built.Nearest(_points[i * 3], _points[i * 3 + 1], _points[i * 3 + 2], out double d) >= 0)
                    sum += d;
            return sum;
        }

        /// <summary>Nearest takes no distance limit, so every tree is searched in full.</summary>
        [Benchmark(Baseline = true, OperationsPerInvoke = Queries), BenchmarkCategory("Nearest")]
        public double Nearest_TreePerType()
        {
            double sum = 0;
            for (int i = 0; i < Queries; i++)
            {
                double x = _points[i * 3], y = _points[i * 3 + 1], z = _points[i * 3 + 2];
                double best = double.PositiveInfinity;
                if (_spheres.Built.Nearest(x, y, z, out double d) >= 0 && d < best) best = d;
                if (_boxes.Built.Nearest(x, y, z, out d) >= 0 && d < best) best = d;
                if (_capsules.Built.Nearest(x, y, z, out d) >= 0 && d < best) best = d;
                if (_triangles.Built.Nearest(x, y, z, out d) >= 0 && d < best) best = d;
                if (best < double.PositiveInfinity) sum += best;
            }
            return sum;
        }

        [Benchmark, BenchmarkCategory("OverlappingPairs")]
        public long OverlappingPairs_OneShapeTree()
        {
            var v = new CountVisitor();
            _shapes.Built.ForEachOverlappingPair(ref v);
            return v.Count;
        }

        /// <summary>
        /// Pairs of one type come from that type's tree. Pairs of two types need a query per primitive: each sphere
        /// queries the box, capsule and triangle trees. Each capsule queries the box and triangle trees, and each box
        /// the triangle tree, with its bounding sphere, and tests what it finds. Two triangles are never a pair.
        /// </summary>
        [Benchmark(Baseline = true), BenchmarkCategory("OverlappingPairs")]
        public long OverlappingPairs_TreePerType()
        {
            var v = new CountVisitor();
            _spheres.Built.ForEachOverlappingPair(ref v);
            _boxes.Built.ForEachOverlappingPair(ref v);
            _capsules.Built.ForEachOverlappingPair(ref v);
            var spheres = _spheres.A;
            for (int i = 0; i < spheres.Length; i++)
            {
                _boxes.Built.QuerySphere(spheres[i].X, spheres[i].Y, spheres[i].Z, spheres[i].R, ref v);
                _capsules.Built.QuerySphere(spheres[i].X, spheres[i].Y, spheres[i].Z, spheres[i].R, ref v);
                _triangles.Built.QuerySphere(spheres[i].X, spheres[i].Y, spheres[i].Z, spheres[i].R, ref v);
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
                _triangles.Built.QuerySphere(c.AX + hx, c.AY + hy, c.AZ + hz, r, ref ct);
            }
            var boxes = _boxes.A;
            var bt = new BoxTriangleVisitor { Triangles = _triangles.A };
            for (int i = 0; i < boxes.Length; i++)
            {
                ref readonly var b = ref boxes[i];
                double hx = 0.5 * (b.MaxX - b.MinX), hy = 0.5 * (b.MaxY - b.MinY), hz = 0.5 * (b.MaxZ - b.MinZ);
                bt.Box = b;
                _triangles.Built.QuerySphere(b.MinX + hx, b.MinY + hy, b.MinZ + hz, Math.Sqrt(hx * hx + hy * hy + hz * hz), ref bt);
            }
            return v.Count + cv.Count + ct.Count + bt.Count;
        }
    }
}
