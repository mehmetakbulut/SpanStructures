using System;
using BenchmarkDotNet.Attributes;
using ShapeOps = SpanStructures.ShapeOps<SpanStructures.Shape, SpanStructures.ShapeLayout>;

namespace SpanStructures.Benchmarks
{
    /// <summary>
    /// Flat and dynamic trees over N primitives of one type, scattered so each sits in about one cell of 100 km.
    /// Query benchmarks report the time of one query out of <see cref="Queries"/>.
    /// </summary>
    [MemoryDiagnoser]
    [GenericTypeArguments(typeof(Sphere4), typeof(SphereOps), typeof(SphereGenerator))]
    [GenericTypeArguments(typeof(Aabb), typeof(AabbOps), typeof(AabbGenerator))]
    [GenericTypeArguments(typeof(Obb), typeof(ObbOps), typeof(ObbGenerator))]
    [GenericTypeArguments(typeof(Capsule), typeof(CapsuleOps), typeof(CapsuleGenerator))]
    [GenericTypeArguments(typeof(Triangle), typeof(TriangleOps), typeof(TriangleGenerator))]
    [GenericTypeArguments(typeof(Shape), typeof(ShapeOps), typeof(SphereAsShapeGenerator))]
    public class PrimitiveBenchmarks<T, TOps, TGen>
        where T : unmanaged where TOps : struct, IPrimitiveOps<T> where TGen : struct, IPrimitiveGenerator<T>
    {
        public const int Queries = 2000;
        private const double Cell = 100_000;

        [Params(1_000, 10_000, 100_000)]
        public int N;

        private T[] _a = null!, _b = null!;
        private Sphere4[] _queries = null!;
        private double[] _rays = null!;
        private FlatPrimitiveBvh<T, TOps> _built = null!, _refitted = null!;
        private DynamicPrimitiveTree<T, TOps> _dynamic = null!;
        private int[] _proxies = null!;
        private bool _flip;

        [GlobalSetup]
        public void Setup()
        {
            var rng = new Random(1);
            var gen = new TGen();
            var ops = new TOps();
            double side = Cell * Math.Pow(N, 1.0 / 3);
            _a = new T[N];
            _b = new T[N];
            for (int i = 0; i < N; i++)
            {
                double x = (rng.NextDouble() - 0.5) * side, y = (rng.NextDouble() - 0.5) * side, z = (rng.NextDouble() - 0.5) * side, size = 100 + rng.NextDouble() * 9_900;
                _a[i] = gen.Make(rng, x, y, z, size);
                double dx = (rng.NextDouble() - 0.5) * 2_000;
                _b[i] = gen.Shift(_a[i], dx, (rng.NextDouble() - 0.5) * 2_000);
            }

            // Sphere and point queries are centred on primitives, spheres with a radius of 0.5 to 2 cells.
            _queries = new Sphere4[Queries];
            _rays = new double[Queries * 6];
            for (int i = 0; i < Queries; i++)
            {
                ops.Centroid(_a[rng.Next(N)], out double cx, out double cy, out double cz);
                _queries[i] = new Sphere4(cx, cy, cz, Cell * (0.5 + rng.NextDouble() * 1.5));
                double dx = rng.NextDouble() - 0.5, dy = rng.NextDouble() - 0.5, dz = rng.NextDouble() - 0.5, l = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                _rays[i * 6 + 3] = dx / l; _rays[i * 6 + 4] = dy / l; _rays[i * 6 + 5] = dz / l;
            }

            // Rays and nearest queries start anywhere in the scene. From inside a primitive, both prune nearly the whole tree.
            for (int i = 0; i < Queries; i++)
                for (int k = 0; k < 3; k++) _rays[i * 6 + k] = (rng.NextDouble() - 0.5) * side;

            _built = new FlatPrimitiveBvh<T, TOps>();
            _built.Build(_a);
            _refitted = new FlatPrimitiveBvh<T, TOps>();
            _refitted.Build(_a);

            // The 2 km margin covers every move between _a and _b, so moves only re-test the fattened boxes.
            _dynamic = new DynamicPrimitiveTree<T, TOps>(2 * N + 2, marginAbsolute: 2_000);
            _proxies = new int[N];
            for (int i = 0; i < N; i++) _proxies[i] = _dynamic.CreateProxy(_a[i], i);
        }

        [Benchmark]
        public void FlatBuild() => _built.Build(_a);

        /// <summary>Sets every primitive, alternating between the two positions, then refits.</summary>
        [Benchmark]
        public void FlatSetRefit()
        {
            _flip = !_flip;
            var src = _flip ? _b : _a;
            for (int i = 0; i < src.Length; i++) _refitted.Set(i, src[i]);
            _refitted.Refit();
        }

        /// <summary>Moves every proxy by up to 1 km, alternating between the two positions.</summary>
        [Benchmark]
        public void DynamicMove()
        {
            _flip = !_flip;
            var src = _flip ? _b : _a;
            for (int i = 0; i < src.Length; i++) _dynamic.MoveProxy(_proxies[i], src[i]);
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public long QuerySphere()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++)
            {
                var v = new CountVisitor();
                _built.QuerySphere(_queries[i].X, _queries[i].Y, _queries[i].Z, _queries[i].R, ref v);
                sink += v.Count;
            }
            return sink;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public long QueryPoint()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++)
            {
                var v = new CountVisitor();
                _built.QueryPoint(_queries[i].X, _queries[i].Y, _queries[i].Z, ref v);
                sink += v.Count;
            }
            return sink;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public long RayCastClosest()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++)
                sink += _built.RayCastClosest(_rays[i * 6], _rays[i * 6 + 1], _rays[i * 6 + 2], _rays[i * 6 + 3], _rays[i * 6 + 4], _rays[i * 6 + 5], double.PositiveInfinity, out _);
            return sink;
        }

        /// <summary>The rays of <see cref="RayCastClosest"/>, stopping at the first hit.</summary>
        [Benchmark(OperationsPerInvoke = Queries)]
        public long RayCastAny()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++)
                if (_built.RayCastAny(_rays[i * 6], _rays[i * 6 + 1], _rays[i * 6 + 2], _rays[i * 6 + 3], _rays[i * 6 + 4], _rays[i * 6 + 5], double.PositiveInfinity)) sink++;
            return sink;
        }

        [Benchmark(OperationsPerInvoke = Queries)]
        public long Nearest()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++) sink += _built.Nearest(_rays[i * 6], _rays[i * 6 + 1], _rays[i * 6 + 2], out _);
            return sink;
        }

        /// <summary>The 5 nearest within 2 cells of the points of <see cref="Nearest"/>.</summary>
        [Benchmark(OperationsPerInvoke = Queries)]
        public long NearestK()
        {
            long sink = 0;
            Span<BvhHit> hits = stackalloc BvhHit[5];
            for (int i = 0; i < Queries; i++) sink += _built.NearestK(_rays[i * 6], _rays[i * 6 + 1], _rays[i * 6 + 2], hits, 2 * Cell);
            return sink;
        }

        [Benchmark]
        public long OverlappingPairs()
        {
            var v = new CountVisitor();
            _built.ForEachOverlappingPair(ref v);
            return v.Count;
        }

        /// <summary>The queries of <see cref="Nearest"/> on the dynamic tree, whose boxes are 2 km fatter.</summary>
        [Benchmark(OperationsPerInvoke = Queries)]
        public long DynamicNearest()
        {
            long sink = 0;
            for (int i = 0; i < Queries; i++) sink += _dynamic.Nearest(_rays[i * 6], _rays[i * 6 + 1], _rays[i * 6 + 2], out _);
            return sink;
        }

        /// <summary>The queries of <see cref="NearestK"/> on the dynamic tree.</summary>
        [Benchmark(OperationsPerInvoke = Queries)]
        public long DynamicNearestK()
        {
            long sink = 0;
            Span<BvhHit> hits = stackalloc BvhHit[5];
            for (int i = 0; i < Queries; i++) sink += _dynamic.NearestK(_rays[i * 6], _rays[i * 6 + 1], _rays[i * 6 + 2], hits, 2 * Cell);
            return sink;
        }

        /// <summary>The pairs of <see cref="OverlappingPairs"/> on the dynamic tree.</summary>
        [Benchmark]
        public long DynamicOverlappingPairs()
        {
            var v = new CountVisitor();
            _dynamic.ForEachOverlappingPair(ref v);
            return v.Count;
        }
    }
}
